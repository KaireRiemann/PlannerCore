#pragma once

#include "optimization/parameterization/coordinates.hpp"
#include <atomic>
#include <memory>
#include <chrono>
#include <deque>
#include <optional>

namespace motion_planner::optimization {

using Timer = std::chrono::steady_clock;
enum class Stop { Gradient, Relative, Iterations, Evaluations, Deadline, LineSearch, Invalid,
                  Stable, Target, Polish, Stalled };
enum class Search { Armijo, WeakWolfe };

/** @brief 给出离线诊断及对照报告共用的退出原因。
 * @param status 实际结束状态。
 * @return 生命周期与进程相同的只读字符串。
 */
inline const char *stopName(Stop status) {
    switch (status) {
        case Stop::Gradient: return "gradient";
        case Stop::Relative: return "relative";
        case Stop::Iterations: return "iterations";
        case Stop::Evaluations: return "evaluations";
        case Stop::Deadline: return "deadline";
        case Stop::LineSearch: return "line_search";
        case Stop::Invalid: return "invalid";
        case Stop::Stable: return "stable";
        case Stop::Polish: return "polish";
        case Stop::Target: return "target";
        case Stop::Stalled: return "stalled";
    }
    return "unknown";
}

struct Budget {
    int iterations = 200;
    int evaluations = 600;
    int history = 32;
    Search search = Search::WeakWolfe;
    double curvature = 0.9;
    int past = 3;
    bool accept_relative_exit = false;
    int backtracks = 32;
    double gradient_tolerance = 1e-6;
    double relative_tolerance = 1e-10;
    std::optional<Timer::time_point> deadline;
    std::shared_ptr<const std::atomic_bool> cancellation;

    static constexpr double armijo = 1e-4;

    /** @brief 重现实验基线的单步停止与单向回溯。
     * @return 旧版历史容量、线搜索和停止窗口，仍可独立调整预算。
     */
    static Budget baseline() {
        Budget budget;
        budget.history = 16;
        budget.search = Search::Armijo;
        budget.past = 1;
        budget.accept_relative_exit = true;
        return budget;
    }

    /** @brief 检查内存、线搜索及迭代预算。
     * @return 所有计数正且两种容差非负有限时为真。
     */
    bool isValid() const {
        return iterations > 0 && evaluations > 0 && history > 0 && backtracks > 0 && past > 0
            && (search == Search::Armijo || search == Search::WeakWolfe)
            && curvature > armijo && curvature < 1.0
            && std::isfinite(gradient_tolerance) && gradient_tolerance >= 0.0
            && std::isfinite(relative_tolerance) && relative_tolerance >= 0.0;
    }
};

struct Solution {
    Decision decision;
    Decision gradient;
    double cost = 0.0;
    Stop stop = Stop::Invalid;
    int iterations = 0;
    int evaluations = 0;

    /** @brief 判定是否持有一次完整接受的求值，超时也可保留供离线分析。
     * @return 有限且与坐标同维时为真，不代表收敛或可执行。
     */
    bool isValid() const {
        return stop != Stop::Invalid && decision.size() > 0 && gradient.size() == decision.size()
            && decision.allFinite() && gradient.allFinite() && std::isfinite(cost);
    }
};

// 只在初值与线搜索接受点调用，返回退出原因或空值。回调不可重入求解器。
using Accepted = std::function<std::optional<Stop>(const Solution &)>;

// 接受点上冻结的初始逆度量。输入输出均为无量纲方向，失败返回空并沿用标量缩放。
using InitialInverse = std::function<std::optional<Decision>(const Solution &, const Decision &)>;

namespace detail {

struct Update {
    Decision step;
    Decision difference;
    double curvature = 0.0;
    double alpha = 0.0;

    /** @brief 拒绝负曲率和数值上近正交的更新。
     * @return 能可靠用于逆 Hessian 递推时为真。
     */
    bool isValid() const {
        constexpr double relative_floor = 1e-12;
        return std::isfinite(curvature) && curvature > relative_floor * step.norm() * difference.norm();
    }
};

/** @brief 用有限记忆双循环计算下降方向。
 * @param current 当前已接受的决策和无量纲梯度。
 * @param inverse 可选的正定逆度量，在线搜索试探期间不调用。
 * @param[in,out] history 按时间升序记录的校正对，借用 alpha 作临时量。
 * @return 负预条件梯度，失去下降性时清空历史并退回最速下降。
 */
inline Decision direction(const Solution &current, const InitialInverse &inverse, std::deque<Update> &history) {
    const auto &gradient = current.gradient;
    Decision result = gradient;
    for (auto iter = history.rbegin(); iter != history.rend(); ++iter) {
        iter->alpha = iter->step.dot(result) / iter->curvature;
        result -= iter->alpha * iter->difference;
    }

    // 在双循环中间仅作用一次归一化逆度量，首步也可用。割线与真实目标梯度保持原坐标。
    if (inverse) {
        const auto mapped = inverse(current, result);
        if (mapped && mapped->size() == result.size() && mapped->allFinite() && mapped->dot(result) > 0.0) {
            result = *mapped;
        }
    }
    if (!history.empty()) {
        result *= history.back().curvature / history.back().difference.squaredNorm();
    }
    for (const auto &update : history) {
        const double beta = update.difference.dot(result) / update.curvature;
        result += (update.alpha - beta) * update.step;
    }
    if (!result.allFinite() || !(result.dot(gradient) > 0.0)) {
        history.clear();
        return -gradient;
    }
    return -result;
}

/** @brief 检查单调时钟截止时间。
 * @param budget 此次求解独立预算。
 * @return 已到或超过截止点时为真。
 */
inline bool expired(const Budget &budget) {
    return (budget.cancellation && budget.cancellation->load(std::memory_order_relaxed))
        || (budget.deadline && Timer::now() >= *budget.deadline);
}

/** @brief 在统一坐标下试探一个物理解并将物理梯度拉回。
 * @param coordinates 固定参考坐标。
 * @param[in,out] evaluate 物理求值器，写入同维梯度。
 * @param[in,out] trial 已设决策的试探记录。
 * @return 映射及求值有效时为真，数值异常视为拒绝该步。
 */
template<typename Evaluate>
bool probe(const Coordinates &coordinates, Evaluate &evaluate, Solution &trial) {
    Decision physical;
    Decision diagonal;
    if (!coordinates.decode(trial.decision, physical, diagonal)) {
        return false;
    }
    try {
        trial.cost = evaluate(physical, trial.gradient);
    } catch (const std::invalid_argument &) {
        return false;
    } catch (const std::domain_error &) {
        return false;
    } catch (const std::runtime_error &) {
        return false;
    }
    if (trial.gradient.size() != diagonal.size()) {
        throw std::logic_error("inconsistent objective gradient");
    }
    trial.gradient.array() *= diagonal.array();
    return trial.gradient.allFinite() && std::isfinite(trial.cost);
}

/** @brief 执行 Armijo 回溯或弱 Wolfe 括区间搜索，失败时不覆盖上一个已接受的决策。
 * @param coordinates 冻结的变量尺度。
 * @param budget 截止时间和计数上限。
 * @param direction 当前下降方向。
 * @param initial 是否以归一化步长开始。
 * @param[in,out] evaluate 物理目标及梯度。
 * @param[in,out] current 累加试探计数并报告退出原因。
 * @param[out] trial 成功才可用的试探结果。
 * @return 满足充分下降且仍在时间预算内时为真。
 */
template<typename Evaluate>
bool search(const Coordinates &coordinates, const Budget &budget, const Decision &direction, bool initial,
            Evaluate &evaluate, Solution &current, Solution &trial) {
    constexpr double expansion = 2.0;
    double lower = 0.0;
    std::optional<double> upper;
    const double slope = current.gradient.dot(direction);
    if (!(slope < 0.0 && std::isfinite(slope))) {
        current.stop = Stop::Stalled;
        return false;
    }
    double step = initial ? 1.0 / std::max(1.0, direction.norm()) : 1.0;
    for (int attempt = 0; attempt < budget.backtracks; ++attempt) {
        if (current.evaluations >= budget.evaluations || expired(budget)) {
            current.stop = expired(budget) ? Stop::Deadline : Stop::Evaluations;
            return false;
        }
        trial.decision = current.decision + step * direction;
        if (trial.decision == current.decision) {
            current.stop = Stop::Stalled;
            return false;
        }
        ++current.evaluations;
        const bool valid = probe(coordinates, evaluate, trial);
        if (expired(budget)) {
            current.stop = Stop::Deadline;
            return false;
        }
        // 未充分下降时收紧上界，已下降但仍太陡时扩大下界，不接受退化的零步长。
        const double sufficient = current.cost + Budget::armijo * step * slope;
        if (!valid || trial.cost > sufficient || trial.cost >= current.cost) {
            upper = step;
        } else if (budget.search == Search::Armijo || trial.gradient.dot(direction) >= budget.curvature * slope) {
            return true;
        } else {
            lower = step;
        }
        const double next = upper ? lower + 0.5 * (*upper - lower) : step * expansion;
        if (!std::isfinite(next) || next == step) {
            current.stop = Stop::Stalled;
            return false;
        }
        step = next;
    }
    current.stop = Stop::LineSearch;
    return false;
}

}  // namespace detail

/** @brief 同时优化内点和时长，每个请求重新建立有限记忆。
 * @param coordinates 参考种子与尺度。
 * @param initial 无量纲初值，可来自旧物理候选。
 * @param budget 单调时间及迭代预算。
 * @param[in,out] evaluate 物理变量目标函数，按时长、逐点 xyz 返回物理梯度。
 * @param accepted 可选的已接受点观察器，借用仅在回调期间有效。
 * @param inverse 可选的初始逆度量，仅在当前接受点构造方向时调用。
 * @return 独立拥有最后接受的解和明确退出原因，初值无效时不返回可用候选。
 */
template<typename Evaluate>
Solution minimize(const Coordinates &coordinates, const Decision &initial, const Budget &budget,
                  Evaluate &&evaluate, const Accepted &accepted = {}, const InitialInverse &inverse = {}) {
    Solution current;
    if (!budget.isValid()) {
        return current;
    }
    if (detail::expired(budget)) {
        current.stop = Stop::Deadline;
        return current;
    }
    current.decision = initial;
    current.evaluations = 1;
    if (!detail::probe(coordinates, evaluate, current)) {
        return current;
    }

    // 每次接受后才写入历史，预算退出保留与梯度一致的最后有效点。
    std::deque<detail::Update> history;
    Solution trial;
    current.stop = Stop::Iterations;
    std::deque<double> costs;
    while (true) {
        if (detail::expired(budget)) {
            current.stop = Stop::Deadline;
            break;
        }
        if (accepted) {
            const auto reason = accepted(current);
            if (reason || detail::expired(budget)) {
                current.stop = detail::expired(budget) ? Stop::Deadline : *reason;
                break;
            }
        }
        const bool stationary = current.gradient.lpNorm<Eigen::Infinity>() <= budget.gradient_tolerance;
        // 绝对数值收敛与物理快停独立。一次回溯的小下降不足以说明驻点。
        if (static_cast<int>(costs.size()) == budget.past) {
            const double reduction = (costs.front() - current.cost) / std::max(1.0, std::abs(costs.front()));
            if (reduction <= budget.relative_tolerance && (budget.accept_relative_exit || !stationary)) {
                current.stop = budget.accept_relative_exit ? Stop::Relative : Stop::Stalled;
                break;
            }
            costs.pop_front();
        }
        if (stationary) {
            current.stop = Stop::Gradient;
            break;
        }
        if (current.iterations >= budget.iterations) {
            break;
        }
        costs.push_back(current.cost);

        // 非下降方向或试探失败时至多重置一次，不丢失已接受状态。
        const Decision direction = detail::direction(current, inverse, history);
        if (!detail::search(coordinates, budget, direction, history.empty(), evaluate, current, trial)) {
            const bool retry = (!history.empty() || inverse) && budget.search == Search::WeakWolfe
                && (current.stop == Stop::Stalled || current.stop == Stop::LineSearch);
            if (!retry) {
                break;
            }
            history.clear();
            current.stop = Stop::Iterations;
            const Decision steepest = -current.gradient;
            if (!detail::search(coordinates, budget, steepest, true, evaluate, current, trial)) {
                break;
            }
        }

        // 跳过非正曲率，避免非凸目标下破坏预条件矩阵的正定性。
        detail::Update update;
        update.step = trial.decision - current.decision;
        update.difference = trial.gradient - current.gradient;
        update.curvature = update.step.dot(update.difference);
        if (update.isValid()) {
            history.push_back(std::move(update));
            if (static_cast<int>(history.size()) > budget.history) {
                history.pop_front();
            }
        }
        current.decision.swap(trial.decision);
        current.gradient.swap(trial.gradient);
        current.cost = trial.cost;
        ++current.iterations;
    }
    return current;
}

}  // namespace motion_planner::optimization
