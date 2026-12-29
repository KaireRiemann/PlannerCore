#pragma once

#include "optimization/cost/objective.hpp"
#include "optimization/geometry/verify.hpp"
#include "optimization/solver/termination.hpp"
#include <type_traits>

namespace motion_planner::optimization {

enum class Timing { Preserve, ArcIfShorter };

/** 在线候选在同一次双循环中由试探进入精修，保留历史和最优已证点。 */
struct Refinement {
    int pilot_steps = 16;
    int polish_steps = 56;
    double minimum_gain = 0.005;

    /** @brief 检查接受步数与无量纲相对收益门槛。
     * @return 试探早于精修上限且收益比例合法时为真。
     */
    bool isValid() const {
        return pilot_steps > 0 && polish_steps > pilot_steps && minimum_gain > 0 && minimum_gain < 1;
    }
};

struct SolveOptions {
    std::optional<Refinement> refinement;
    Budget budget;
    Conditioning scales;
    Stability stability;
    Timing timing = Timing::Preserve;
    double minimum_s = 0.01;
    double cruise_fraction = 0.85;
    int verification_depth = 10;
    std::optional<QualityGoal> goal;
    bool allow_stable_exit = true;
    bool allow_stretch = true;
    bool first_feasible = false;

    /** @brief 校验初始时间分配、搜索和硬验证选项。
     * @return 所有预算、物理尺度及可选目标合法时为真。
     */
    bool isValid() const {
        return (!refinement || refinement->isValid()) && budget.isValid() && scales.isValid() && stability.isValid()
            && (timing == Timing::Preserve || timing == Timing::ArcIfShorter)
            && minimum_s > 0.0 && std::isfinite(minimum_s)
            && cruise_fraction > 0.0 && cruise_fraction <= 1.0
            && verification_depth >= 0 && verification_depth <= maximum_verification_depth
            && (!goal || goal->isValid());
    }
};

struct MetricStats {
    int attempts = 0;
    int builds = 0;
    int fallbacks = 0;

    /** @brief 检查单次求解的度量工作量。
     * @return 每次方向至多组装一次、回退一次时为真。
     */
    bool isValid() const {
        return builds >= 0 && fallbacks >= 0 && builds <= attempts && fallbacks <= attempts;
    }
};

struct Candidate {
    Variables physical;
    Breakdown terms;
    int iteration = 0;
    bool original = false;

    /** @brief 检查通过走廊与运动学复核的独立快照。
     * @return 物理状态和分项合法时为真，不表示已通过最新地图。
     */
    bool isValid() const {
        return physical.isValid() && terms.isValid() && iteration >= 0;
    }
};

struct VerifiedResult {
    std::optional<Candidate> best;
    MetricStats metric;
    Stop stop = Stop::Invalid;
    int iterations = 0;
    int evaluations = 0;
    int checks = 0;
    bool used_arc = false;
    int stretch_trials = 0;
    bool stretched = false;
    std::optional<double> first_cost;
    std::optional<int> first_clear;

    /** @brief 区分有效回退候选与无解，数值停滞不视为收敛。
     * @return 已完成至少一次独立复核且保留了物理快照时为真。
     */
    bool isValid() const {
        return metric.isValid() && best && best->isValid() && checks > 0 && evaluations > 0
            && (!first_cost || std::isfinite(*first_cost));
    }
};

/** 固定一个请求的优化和硬约束副本。每个实例串行使用，回调外部数据须在整个求解期间冻结。 */
template<int Degree, class Options = SolveOptions>
class VerifiedSolver {
    using Request = Problem<Degree>;
    using Curve = typename Request::Curve;
    /** @brief 硬问题统一定义边界及其微分，避免优化、验证和交付三者使用不同映射。
     * @param soft 带软罚项和引导的独立副本。
     * @param hard 交付时使用的冻结边界定义。
     * @return 使用同一端点生成规则的优化请求，变量维度冲突由构造函数拒绝。
     */
    static Request bindBoundary(Request soft, const Request &hard) {
        soft.boundary = hard.boundary;
        return soft;
    }

    Request soft_;
    Objective<Degree> objective_;
    Request hard_;
    Options options_;
    typename Curve::Gradient gradient_;
    Variables state_;
    Breakdown terms_;

    /** @brief 评价一次物理试探并保存同步的曲线与分项，仅接受点回调可以读取。
     * @param physical 先秒数后逐行世界系内点（米）。
     * @param[out] gradient 同序物理梯度。
     * @return 已加权目标，非法试探向线搜索抛出异常。
     */
    double evaluate(const Decision &physical, Decision &gradient) {
        unpack(physical, hard_.guide.durations_s.size(), state_, soft_.guide.boundary.size());
        terms_ = objective_.evaluate(state_, gradient_);
        pack(gradient_.durations, gradient_.points, gradient, objective_.boundaryGradient());
        return terms_.total();
    }

    /** @brief 计算物理能量，禁用能量项时仍按独立质量要求复算。
     * @return 当前曲线未加权的 jerk 或 snap 平方积分。
     */
    double physicalEnergy() const {
        if (soft_.policy.weights.energy > 0.0) {
            return terms_.energy / soft_.policy.weights.energy;
        }
        typename Curve::Gradient scratch;
        return minimumEnergy(objective_.curve(), scratch);
    }

    /** @brief 对当前接受点检查独立质量要求。
     * @return 配置了目标并达到全部门槛时为真。
     */
    bool meetsGoal() const {
        if (!options_.goal) {
            return false;
        }
        const auto &goal = *options_.goal;
        const double total_s = state_.durations_s.sum();
        if (terms_.total() > goal.max_cost || total_s > goal.max_duration_s) {
            return false;
        }
        return goal.reached(terms_.total(), total_s, physicalEnergy());
    }

    /** @brief 仅允许独立验证通过的候选覆盖旧结果。
     * @param step 求解器接受步，初值为零。
     * @param original 是否为时间重分配前的保底种子。
     * @param target 是否满足显式质量要求，优先于仅满足硬限的低代价点。
     * @param[in,out] result 持有副本及复核次数。
     * @return 候选在预算内通过全部走廊和物理限制时为真。
     */
    bool consider(int step, bool original, bool target, VerifiedResult &result) const {
        if (detail::expired(options_.budget)) {
            return false;
        }
        ++result.checks;
        const auto status = verify(hard_, objective_.curve().normalizedCoefficients(),
                                   state_.durations_s, options_.verification_depth);
        if (status != Check::Clear || detail::expired(options_.budget)) {
            return false;
        }
        if (!result.first_clear) {
            result.first_clear = step;
        }
        if (target || !result.best || terms_.total() < result.best->terms.total()) {
            result.best = Candidate{state_, terms_, step, original};
        }
        return true;
    }

    /** @brief 时间有富余而能量过大时，单独试验整体放慢，绝不改变主求解器的迭代历史。
     * @param step 当前已接受步数和物理评价计数。
     * @param[in,out] remaining 扣除独立试探消耗的求值名额，不能超过总预算。
     * @param[in,out] result 通过新目标和硬约束复核才替换候选。
     * @return 试探满足完整质量要求时为真。非零端速下比例仅用于提议，必须重新生成。
     */
    bool tryStretch(const Solution &step, Budget &remaining, VerifiedResult &result) const {
        if (!options_.allow_stretch || !options_.goal || remaining.evaluations <= step.evaluations
            || detail::expired(remaining) || !soft_.integrals.empty() || !soft_.events.empty()) {
            return false;
        }
        const auto &goal = *options_.goal;
        const double total_s = state_.durations_s.sum();
        if (step.cost > goal.max_cost || total_s >= goal.max_duration_s || goal.max_energy <= 0.0) {
            return false;
        }
        const double energy = physicalEnergy();
        if (energy <= goal.max_energy) {
            return false;
        }

        // 固定形状的能量按时长的负次数幂缩放。只使用不超过时间上限的有限比例。
        constexpr double slack = 1.01;
        const double estimate = std::pow(energy / goal.max_energy, 1.0 / Degree);
        const double limit = goal.max_duration_s / total_s;
        if (!(estimate <= limit)) {
            return false;
        }
        Variables proposal = state_;
        proposal.durations_s *= std::min(estimate * slack, limit);
        --remaining.evaluations;
        ++result.stretch_trials;
        ++result.evaluations;
        try {
            Objective<Degree> probe(soft_);
            typename Curve::Gradient gradient;
            const Breakdown report = probe.evaluate(proposal, gradient);
            const double actual = minimumEnergy(probe.curve(), gradient);
            if (!goal.reached(report.total(), proposal.durations_s.sum(), actual)) {
                return false;
            }
            ++result.checks;
            const auto check = verify(hard_, probe.curve().normalizedCoefficients(),
                                      proposal.durations_s, options_.verification_depth);
            if (check != Check::Clear || detail::expired(remaining)) {
                return false;
            }
            result.best = Candidate{proposal, report, step.iterations, false};
            result.stretched = true;
            return true;
        } catch (const std::runtime_error &) {
            return false;
        } catch (const std::invalid_argument &) {
            return false;
        } catch (const std::domain_error &) {
            return false;
        }
    }

    /** @brief 在切换到探索初值之前验证原始种子，原始评价纳入总预算。
     * @param seed 调用方提供的世界系物理种子。
     * @param[in,out] result 保存原始可行候选和累计次数。
     * @return 原始种子已达到目标时为真，事件域不足等失败不会伪造候选。
     */
    bool preserve(const Variables &seed, VerifiedResult &result) {
        Decision physical;
        Decision gradient;
        pack(seed.durations_s, seed.points_m, physical, seed.boundary);
        ++result.evaluations;
        try {
            result.first_cost = evaluate(physical, gradient);
        } catch (const std::invalid_argument &) {
            return false;
        } catch (const std::domain_error &) {
            return false;
        } catch (const std::runtime_error &) {
            return false;
        }
        const bool target = meetsGoal();
        return consider(0, true, target, result) && target;
    }

public:
    /** @brief 分开冻结优化请求和硬限制，禁止混用端点与网格维度。
     * @param soft 包含软余量和权重的请求。
     * @param hard 边界映射及直接代价、原始走廊与物理硬限，验证不依赖软罚权。
     * @param options 预条件、时长下界、独立预算和可选质量要求，非法时抛参数异常。
     */
    VerifiedSolver(const Request &soft, const Request &hard, const Options &options)
        : soft_(bindBoundary(soft, hard)), objective_(soft_), hard_(hard), options_(options) {
        if (!options.isValid() || !hard.isValid() || soft.head != hard.head || soft.tail != hard.tail
            || soft.guide.durations_s.size() != hard.guide.durations_s.size()
            || soft.guide.boundary.size() != hard.guide.boundary.size()
            || bool(soft.boundary) != bool(hard.boundary)
            || (soft.boundary && (!std::is_same_v<Options, SolveOptions> || options.timing != Timing::Preserve))) {
            throw std::invalid_argument("incompatible offline verification request");
        }
    }

    /** @brief 使用引导轨迹的段时长和内点作为物理初值。
     * @return 已验证候选及实际退出原因。默认不压缩引导时间。
     */
    VerifiedResult solve() {
        return solve(soft_.guide);
    }

    /** @brief 热启动以输入物理种子建立固定坐标，正则引导中心保留在原请求中。
     * @param seed 初始内点和各段秒数，形状须与请求一致且严格大于下界。
     * @return 最佳已验证轨迹及实际退出原因。无候选或超时不能推断执行许可。
     */
    VerifiedResult solve(const Variables &seed) {
        VerifiedResult result;
        Budget remaining = options_.budget;
        if (detail::expired(remaining)) {
            result.stop = Stop::Deadline;
            return result;
        }
        // 时间雅可比、空间尺度和坐标原点必须与本次热启动一致。旧坐标系的历史不复用。
        auto timing_request = soft_;
        timing_request.guide = seed;
        const Coordinates coordinates(timing_request, options_.minimum_s, options_.scales);
        Decision initial = coordinates.encode(seed);
        if (options_.timing == Timing::ArcIfShorter && remaining.evaluations > 1) {
            const auto proposal = arcSeed(timing_request, options_.cruise_fraction, options_.minimum_s);
            if (proposal && proposal->durations_s.sum() < seed.durations_s.sum()) {
                if (preserve(seed, result)) {
                    result.stop = Stop::Target;
                    return result;
                }
                initial = coordinates.encode(*proposal);
                remaining.evaluations -= result.evaluations;
                result.used_arc = true;
            }
        }

        // 观察器只使用与最后一次成功试探严格同步的局部缓存，拒绝点不会被存为候选。
        StabilityWindow window(options_.stability);
        std::optional<double> best_checkpoint;
        const auto accepted = [&](const Solution &step) -> std::optional<Stop> {
            if (!result.used_arc && step.iterations == 0) {
                result.first_cost = step.cost;
            }
            const bool target = meetsGoal();
            // 有显式质量门槛时，在原始保底点之外跳过显然不达标的昂贵复核。
            const bool inspect = !options_.goal || step.iterations == 0 || !result.best
                || step.cost <= options_.goal->max_cost || step.iterations == remaining.iterations;
            const bool clear = inspect && consider(step.iterations, !result.used_arc && step.iterations == 0,
                                                   target, result);
            const bool stable = window.append(step, state_, terms_, hard_.policy, clear);
            if (clear && (options_.first_feasible || target || tryStretch(step, remaining, result))) {
                return Stop::Target;
            }
            // 只在已有独立硬证时截断低收益精修。首次获证较晚时仍保留该点。
            if (options_.refinement && result.best) {
                const auto &stage = *options_.refinement;
                if (step.iterations >= stage.polish_steps) {
                    return Stop::Polish;
                }
                if (step.iterations % stage.pilot_steps == 0) {
                    const double best = result.best->terms.total();
                    if (best_checkpoint && best >= *best_checkpoint - stage.minimum_gain *
                        std::max(1.0, std::abs(*best_checkpoint))) {
                        return Stop::Stable;
                    }
                    best_checkpoint = best;
                }
            }
            if (!options_.goal && options_.allow_stable_exit && stable) {
                return Stop::Stable;
            }
            return std::nullopt;
        };
        const auto objective = [this](const Decision &point, Decision &gradient) {
            return evaluate(point, gradient);
        };

        // 只有离线实验显式注入非标量度量，在线不实例化 Hessian。
        InitialInverse inverse;
        if constexpr (!std::is_same_v<Options, SolveOptions>) {
            inverse = options_.makeInverse(objective_, coordinates, soft_.policy.weights, result.metric);
        }
        const auto solution = minimize(coordinates, initial, remaining, objective, accepted, inverse);
        result.iterations = solution.iterations;
        result.evaluations += solution.evaluations;
        result.stop = solution.stop;
        return result;
    }
};

}  // namespace motion_planner::optimization
