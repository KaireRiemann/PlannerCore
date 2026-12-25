#pragma once

#include "cases.hpp"
#include "optimization/solver/verified.hpp"

namespace motion_planner::optimization::comparison {

/** @brief 验证探索初值不可行时保留原始候选，空预算和过期时不伪造通过状态。
 * @return 原始候选、首次达标、超时和无可行解的语义均正确时为真。
 */
inline bool checkFallback() {
    auto hard = zigzag(1, 0.0);
    hard.head.col(Velocity).setZero();
    constexpr double safe_s = 4.0;
    hard.guide.durations_s.setConstant(safe_s);
    const auto soft = reserveForReplay(hard);
    SolveOptions options;
    options.timing = Timing::ArcIfShorter;
    options.budget.evaluations = 2;
    const auto fallback = VerifiedSolver<degree>(soft, hard, options).solve(hard.guide);
    if (!fallback.isValid() || !fallback.used_arc || !fallback.best->original
        || fallback.stop != Stop::Evaluations || fallback.evaluations != options.budget.evaluations
        || fallback.best->physical.durations_s != hard.guide.durations_s) {
        return false;
    }

    // 已经达标的原始物理解应在第一次检查时直接返回。
    options.goal = QualityGoal{100.0, safe_s, 100.0};
    const auto ready = VerifiedSolver<degree>(soft, hard, options).solve(hard.guide);
    if (!ready.isValid() || ready.stop != Stop::Target || ready.evaluations != 1 || ready.used_arc) {
        return false;
    }
    options.budget.evaluations = 1;
    auto unsafe = hard.guide;
    unsafe.durations_s.setConstant(0.5);
    const auto rejected = VerifiedSolver<degree>(soft, hard, options).solve(unsafe);
    options.budget.deadline = Timer::now();
    const auto expired = VerifiedSolver<degree>(soft, hard, options).solve(hard.guide);
    return !rejected.best && rejected.stop == Stop::Evaluations && !expired.best
        && expired.stop == Stop::Deadline && expired.evaluations == 0;
}

/** @brief 检查能量门槛与目标权重独立，额外时间试探也占用评价预算。
 * @return 达标点必须重新验证，预算不足时只能返回未达标的保底解。
 */
inline bool checkEnergyGoal() {
    auto hard = zigzag(1, 0.0);
    hard.head.col(Velocity).setZero();
    hard.guide.durations_s.setConstant(2.0);
    auto soft = reserveForReplay(hard);
    soft.policy.weights.energy = 0.0;
    Objective<degree> judge(soft);
    Curve::Gradient gradient;
    judge.evaluate(soft.guide, gradient);
    const double energy = minimumEnergy(judge.curve(), gradient);
    SolveOptions options;
    options.timing = Timing::Preserve;
    options.budget.evaluations = 1;
    options.goal = QualityGoal{30.0, 2.5, 0.7 * energy};
    const auto limited = VerifiedSolver<degree>(soft, hard, options).solve(hard.guide);
    if (!limited.isValid() || limited.stop != Stop::Evaluations || limited.stretch_trials != 0) {
        return false;
    }

    // 只增加一个评价名额，允许试一次等比例拉长，并对最终能量重新解析积分。
    options.budget.evaluations = 2;
    const auto result = VerifiedSolver<degree>(soft, hard, options).solve(hard.guide);
    if (!result.isValid() || result.stop != Stop::Target || !result.stretched
        || result.evaluations != options.budget.evaluations || result.checks != 2 || result.iterations != 0) {
        return false;
    }
    const auto &values = result.best->physical;
    const double cost = judge.evaluate(values, gradient).total();
    return options.goal->reached(cost, values.durations_s.sum(), minimumEnergy(judge.curve(), gradient));
}

/** @brief 检查物理快停的窗口、连续复核与失败重置。
 * @return 未连续通过或发生大位移时不能触发快停。
 */
inline bool checkStability() {
    const auto request = zigzag(3, 0.0);
    Stability config;
    StabilityWindow window(config);
    Solution step;
    step.cost = 1.0;
    Breakdown report;
    auto state = request.guide;
    for (; step.iterations <= config.minimum_iterations; ++step.iterations) {
        if (window.append(step, state, report, request.policy, true)) {
            return false;
        }
    }
    if (window.append(step, state, report, request.policy, false)) {
        return false;
    }
    state.points_m.row(0) += (2.0 * config.displacement_m * Vector::UnitX()).transpose();
    return !window.append(step, state, report, request.policy, true)
        && !window.append(step, state, report, request.policy, true)
        && window.append(step, state, report, request.policy, true);
}

}  // namespace motion_planner::optimization::comparison
