#pragma once

#include "quality.hpp"
#include "optimization/solver/preconditioner.hpp"
#include "optimization/solver/termination.hpp"
#include "reference.hpp"
#include <traj_opt/costfunctional/temporalmap/quad_inv_time_map.hpp>
#include <utils/optimization/fast_lbfgs.hpp>

namespace motion_planner::optimization::comparison {

using Native = math_utils::FastLbfgs;
using Kernel = math_utils::lbfgs;

/** @brief 复现 state2state 运行配置的快速停止与数值回退设置。
 * @param dimension 请求的实际优化维数。
 * @return 与 ExpTrajOpt::configureFastLbfgs 相同的运行参数。
 */
inline Native::Options runtimeOptions(int dimension) {
    constexpr int memory = 32;
    Native::Options options;
    options.mem_size = std::min(memory, std::max(3, dimension));
    options.fallback_mem_size = 256;
    options.early_stop_enabled = true;
    options.step_bound_enabled = false;
    options.window = 3;
    options.min_iterations = 10;
    options.consecutive = 1;
    options.rel_cost = 1e-3;
    options.rel_step = 2e-2;
    options.rel_penalty = 5e-2;
    options.phase0_guards_en = false;
    options.past = 3;
    options.delta = 5e-6;
    options.g_epsilon = 0.0;
    options.min_step = 1e-32;
    options.max_linesearch = 64;
    return options;
}

struct Outcome {
    Variables physical;
    double cost = 0.0;
    int steps = 0;
    int calls = 0;
    std::string reason;
    bool stretched = false;
    bool used_arc = false;
    std::optional<Timer::time_point> observed_at{};
    MetricStats metric{};

    /** @brief 检查本次独立运行的计数及候选。
     * @return 保留有限物理量和退出原因时为真，不代表通过复核。
     */
    bool isValid() const {
        return metric.isValid() && physical.isValid() && std::isfinite(cost) && steps >= 0 && calls > 0 && !reason.empty();
    }
};

/** @brief 对双方导出的实际多项式独立审核能量和连续硬限。
 * @param hard 原始未收紧的世界系请求。
 * @param blocks 归一化升幂系数，调用期间只读。
 * @param times_s 最后接受的段时长。
 * @param cost 同口径的目标函数。
 * @param goal 与原版结果关联的固定质量门槛。
 * @return 目标、时间、能量和所有物理硬限通过时为真。
 */
inline bool matches(const Request &hard, const Blocks &blocks, const Decision &times_s,
                    double cost, const QualityGoal &goal) {
    constexpr int depth = 10;
    double integral = 0.0;
    for (Index piece = 0; piece < times_s.size(); ++piece) {
        integral += energy(blocks[piece], times_s(piece));
    }
    return goal.reached(cost, times_s.sum(), integral)
        && verify(hard, blocks, times_s, depth) == Check::Clear;
}

/** 原生 MINCO 评价和原生求解器。外部接口仅在本测试翻译单元参与链接。 */
class NativeRun {
    Reference reference_;
    const Request &hard_;
    std::optional<QualityGoal> goal_;
    temporal_map::QuadInvTimeMap map_;
    Decision physical_;
    Decision diagonal_;
    Index pieces_;
    int calls_ = 0;
    int steps_ = 0;
    std::optional<Outcome> first_;

    /** @brief 使用原版时间映射，路点维持运行配置的直接物理坐标。
     * @param decision 原版非约束变量。
     */
    void decode(const Decision &decision) {
        physical_ = decision;
        diagonal_.setOnes(pieces_);
        for (Index piece = 0; piece < pieces_; ++piece) {
            physical_(piece) = map_.toTime(decision(piece));
            diagonal_(piece) = map_.backward(decision(piece), physical_(piece), 1.0);
        }
    }

    /** @brief 记录原版每次实际试探，使用原版 MINCO 和管理器。
     * @param decision 原生变量。
     * @param[out] gradient 原版非约束变量的偏导。
     * @return 原版软目标。
     */
    double evaluate(const Decision &decision, Decision &gradient) {
        ++calls_;
        decode(decision);
        const double cost = reference_.evaluate(physical_, gradient);
        gradient.head(pieces_).array() *= diagonal_.array();
        return cost;
    }

    /** @brief 获取原版停止策略需要的物理量和原版真实违反日志。
     * @param decision 线搜索已接受的决策。
     * @return 独立日志与秒数、世界系内点副本。
     */
    Native::PhysicalSnapshot snapshot(const Decision &decision) {
        decode(decision);
        Variables values;
        unpack(physical_, pieces_, values);
        Native::PhysicalSnapshot snapshot;
        snapshot.durations = values.durations_s;
        snapshot.waypoints = values.points_m.transpose();
        snapshot.penalty_log = reference_.penaltyLog();
        snapshot.corridor_scale = hard_.policy.position_scale_m;
        return snapshot;
    }

    /** @brief 在接受点检查首次达到共同目标的时刻。
     * @param cost 当前原版凸包代价。
     * @return 达标时允许停止，任何超限点均继续。
     */
    bool reached(double cost) const {
        if (!goal_ || cost > goal_->max_cost || physical_.head(pieces_).sum() > goal_->max_duration_s) {
            return false;
        }
        return matches(hard_, reference_.coefficients(), physical_.head(pieces_), cost, *goal_);
    }

    /** @brief 记录原生快停运行中的首次达标快照，观察器不会中断原版。
     * @param cost 已接受的凸包目标。
     * @param iteration 原版累计接受步数。
     */
    void record(double cost, int iteration) {
        if (first_ || !reached(cost)) {
            return;
        }
        Outcome result;
        unpack(physical_, pieces_, result.physical);
        result.cost = cost;
        result.calls = calls_;
        result.steps = iteration;
        result.reason = "observed";
        result.observed_at = Timer::now();
        first_ = std::move(result);
    }

public:
    /** @brief 初始化一次原版求解。
     * @param soft 统一的软目标输入。
     * @param hard 原硬限，调用方须持有至 run 结束。
     * @param goal 为空时不观察门槛，非空时按运行协议记录或停止。
     */
    NativeRun(const Request &soft, const Request &hard, std::optional<QualityGoal> goal)
        : reference_(soft), hard_(hard), goal_(goal), pieces_(hard.guide.durations_s.size()) {}

    /** @brief 调用外部原版求解器，所有回调只在同步调用期间借用本实例。
     * @param kernel 是否直接用原版内核在门槛处停止，关闭则使用真实 FastLbfgs。
     * @param iteration_limit 原版内核模式的最大接受次数，原生快停模式沿用上游设置。
     * @return 终态计数与物理量。记录原版退出码，失败不视为达标。
     */
    Outcome run(bool kernel, int iteration_limit) {
        Decision decision;
        pack(hard_.guide.durations_s, hard_.guide.points_m, decision);
        for (Index piece = 0; piece < pieces_; ++piece) {
            decision(piece) = map_.toTau(decision(piece));
        }
        const auto options = runtimeOptions(static_cast<int>(decision.size()));
        const Kernel::lbfgs_evaluate_t objective = [](auto context, const Decision &point, Decision &gradient) {
            return static_cast<NativeRun *>(context)->evaluate(point, gradient);
        };
        double cost = 0.0;
        std::string reason;
        if (kernel) {
            reason = runToGoal(options, objective, decision, cost, iteration_limit);
        } else {
            Native solver;
            solver.setOptions(options);
            solver.reset();
            const Native::SnapshotCallback state = [](auto context, const Decision &point) {
                return static_cast<NativeRun *>(context)->snapshot(point);
            };
            const Decision restart = decision;
            const Native::AcceptedObserver observer =
                [](auto context, const Decision &, const Decision &, double value, std::size_t iteration) {
                    static_cast<NativeRun *>(context)->record(value, static_cast<int>(iteration));
                };
            const int status = solver.run(decision, cost, objective, nullptr, this, state, true,
                                          &restart, goal_ ? observer : nullptr);
            if (first_) {
                return *first_;
            }
            steps_ = static_cast<int>(solver.report().iterations);
            reason = solver.acceptedFastStop() ? "fast" : "native_" + std::to_string(status);
            if (solver.report().fallback_used) {
                reason += "_fallback";
            }
        }
        decode(decision);
        Outcome result;
        unpack(physical_, pieces_, result.physical);
        result.steps = steps_;
        result.calls = calls_;
        result.cost = cost;
        result.reason = reason;
        return result;
    }

private:
    /** @brief 直接使用原版弱 Wolfe 内核，替换在线取消条件以测到共同质量所需的工作量。
     * @param options 与运行配置相同的线搜索和记忆参数。
     * @param objective 原版 MINCO 目标。
     * @param[in,out] decision 原生初值和最后接受点。
     * @param[out] cost 该接受点的实际代价。
     * @param iteration_limit 与同组 NUBS 相同的最大接受步数。
     * @return 质量门槛或原始内核退出码。
     */
    std::string runToGoal(const Native::Options &options, Kernel::lbfgs_evaluate_t objective,
                          Decision &decision, double &cost, int iteration_limit) {
        Kernel::lbfgs_parameter_t params;
        params.mem_size = options.mem_size;
        params.max_iterations = iteration_limit;
        params.max_linesearch = options.max_linesearch;
        params.min_step = options.min_step;
        params.g_epsilon = options.g_epsilon;
        params.past = options.past;
        params.delta = options.delta;
        const Kernel::lbfgs_progress_t progress =
            [](auto context, const Decision &, const Decision &, double value, double, int iteration, int) {
                auto &run = *static_cast<NativeRun *>(context);
                run.steps_ = iteration;
                return run.reached(value) ? 1 : 0;
            };
        const int status = Kernel::lbfgs_optimize(decision, cost, objective, nullptr, progress, this, params);
        return status == Kernel::LBFGS_CANCELED ? "target" : "kernel_" + std::to_string(status);
    }
};

}  // namespace motion_planner::optimization::comparison
