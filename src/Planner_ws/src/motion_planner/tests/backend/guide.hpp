#pragma once

#include "cases.hpp"
#include "optimization/parameterization/guide.hpp"
#include "optimization/solver/verified.hpp"

namespace motion_planner::optimization::comparison {

/** @brief 检查不同采样密度下带时引导的分段、时间原点和非法时间拒绝。
 * @return 只按已绑定时间戳构造物理时长且不生成多余变量时为真。
 */
inline bool checkTimedGuide() {
    auto request = zigzag(2, 0.0);
    request.guide = {};
    const SolveOptions options;
    GuidePath path;
    constexpr Index samples = 4;
    path.samples_m.resize(samples, Vector::RowsAtCompileTime);
    path.samples_m << 0.0, 0.0, 0.0,
                      0.1, 0.1, 0.0,
                      1.0, 0.0, 0.0,
                      2.0, 0.0, 0.0;
    path.knots = {0, 2, 3};
    Eigen::VectorXd stamps(samples);
    stamps << 30.0, 30.1, 31.5, 34.0;
    path.stamps_s = stamps;
    const auto build = [&]() {
        return makeGuide(request, path, options.minimum_s, options.cruise_fraction);
    };
    const auto guide = build();
    if (!guide || !guide->durations_s.isApprox(Eigen::Vector2d(1.5, 2.5))
        || !guide->points_m.row(0).isApprox(Vector::UnitX().transpose())) {
        return false;
    }

    // 坐标维度只取决于段数，增加路径采样点不引入任何优化自由度。
    request.guide = *guide;
    const Coordinates map(request, options.minimum_s, options.scales);
    const Decision start = map.encode(*guide);
    constexpr Index expected = 2 + Vector::RowsAtCompileTime;
    if (start.size() != expected || !start.isZero()) {
        return false;
    }
    stamps << 30.0, 30.1, 30.1, 34.0;
    path.stamps_s = stamps;
    if (build()) {
        return false;
    }
    path.stamps_s.reset();
    path.knots = {0, 3, 2};
    return !build();
}

/** @brief 检查空间路径的真实折线长度、转弯限速及事件时域。
 * @return 直线剖面符合解析解，弯路耗时更长，非法输入不退化为虚假时长。
 */
inline bool checkUntimedGuide() {
    auto request = zigzag(1, 0.0);
    request.head.col(Velocity).setZero();
    request.guide = {};
    GuidePath path;
    constexpr Index middle = 1;
    constexpr Index samples = 3;
    path.samples_m.resize(samples, Vector::RowsAtCompileTime);
    path.samples_m << 0.0, 0.0, 0.0,
                      0.5, 0.0, 0.0,
                      1.0, 0.0, 0.0;
    path.knots = {0, samples - 1};
    const auto build = [&]() {
        return makeGuide(request, path, minimum_s, 1.0);
    };
    const auto straight = build();
    const double expected_s = 2.0 / std::sqrt(request.policy.acceleration_m_s2);
    if (!straight || std::abs(straight->durations_s.sum() - expected_s) > 1e-12) {
        return false;
    }

    // 单段内的转角也应降低局部速度。固定时刻事件超出分配时域必须显式拒绝。
    path.samples_m.row(middle).y() = 0.3;
    const auto bent = build();
    if (!bent || bent->durations_s.sum() <= expected_s) {
        return false;
    }
    request.events.push_back({bent->durations_s.sum() + 1.0, [](const Sample &) { return Differential{}; }});
    if (build()) {
        return false;
    }
    request.events.clear();
    path.samples_m.row(middle).setZero();
    return !build();
}

/** @brief 检查可信引导和不同时间网格的热启动在初始预算内都不被压缩。
 * @return 原始段时长保留且两次调用不共享历史时为真。
 */
inline bool checkWarmTime() {
    auto request = zigzag(1, 0.0);
    request.head.col(Velocity).setZero();
    request.guide.durations_s.setConstant(4.0);
    SolveOptions options;
    options.budget.evaluations = 2;
    VerifiedSolver<degree> solver(reserveForReplay(request), request, options);
    const auto guide = solver.solve();
    auto seed = request.guide;
    seed.durations_s.setConstant(3.0);
    const auto warm = solver.solve(seed);
    return guide.isValid() && warm.isValid() && !guide.used_arc && !warm.used_arc
        && guide.first_cost && warm.first_cost && *guide.first_cost > *warm.first_cost;
}

}  // namespace motion_planner::optimization::comparison
