#pragma once

#include "cases.hpp"

namespace motion_planner::optimization::comparison {

/** @brief 检查逐轴尺度、非均匀时间映射、反解和解析雅可比。
 * @return 所有轴的中心差分和时间下界一致时为真。
 */
inline bool checkScaling() {
    auto request = zigzag(5, 0.3);
    request.guide.durations_s(0) *= 0.25;
    const Conditioning config;
    const auto axes = spatialScales(request, config);
    if (axes.minCoeff() < config.min_length_m || axes.maxCoeff() > config.max_length_m
        || axes.minCoeff() == axes.maxCoeff()) {
        return false;
    }
    const Coordinates map(request, minimum_s, config);
    const auto origin = map.encode(request.guide);
    const Decision decision = Decision::LinSpaced(origin.size(), -0.3, 0.9);
    Decision physical;
    Decision diagonal;
    Variables values;
    if (!map.decode(decision, physical, diagonal) || diagonal.minCoeff() <= 0.0) {
        return false;
    }
    const Index pieces = request.guide.durations_s.size();
    unpack(physical, pieces, values);
    if (!map.encode(values).isApprox(decision, 1e-12)) {
        return false;
    }

    // 正负时间分支和不同走廊轴的缩放都必须只作用于对应的一个变量。
    constexpr double step = 1e-6;
    constexpr double tolerance = 1e-8;
    for (Index axis = 0; axis < decision.size(); ++axis) {
        const Decision offset = step * Decision::Unit(decision.size(), axis);
        Decision upper;
        Decision lower;
        Decision scratch;
        if (!map.decode(decision + offset, upper, scratch) || !map.decode(decision - offset, lower, scratch)) {
            return false;
        }
        const Decision numeric = (upper - lower) / (2.0 * step);
        if (!numeric.isApprox(diagonal(axis) * Decision::Unit(decision.size(), axis), tolerance)) {
            return false;
        }
    }
    return true;
}

/** @brief 检查梯形时间分配的退化弦、事件时域和短路径三角形情况。
 * @return 拒绝无效初值并满足静止端点解析时间时为真。
 */
inline bool checkTiming() {
    auto single = zigzag(1, 0.0);
    single.head.col(Velocity).setZero();
    const auto triangular = arcSeed(single, 1.0, minimum_s);
    const double expected_s = 2.0 / std::sqrt(single.policy.acceleration_m_s2);
    if (!triangular || std::abs(triangular->durations_s.sum() - expected_s) > 1e-12) {
        return false;
    }
    single.events.push_back({expected_s + 1.0, [](const Sample &) { return Differential{}; }});
    if (arcSeed(single, 1.0, minimum_s)) {
        return false;
    }
    const auto outside = zigzag(4, 0.5);
    const Conditioning config;
    const auto scales = spatialScales(outside, config);
    if (arcSeed(outside, 1.0, minimum_s) || scales.maxCoeff() == scales.minCoeff()
        || scales.minCoeff() < config.min_length_m) {
        return false;
    }
    auto repeated = zigzag(3, 0.2);
    repeated.guide.points_m.row(0) = repeated.head.col(Position).transpose();
    return !arcSeed(repeated, 1.0, minimum_s);
}

/** @brief 在物理时长的一维凸二次项上强制步长扩大，检查弱 Wolfe 与严格评价计数。
 * @return 首次成功步满足曲率条件，预算退出未覆盖旧点时为真。
 */
inline bool checkWolfe() {
    const auto request = zigzag(1, 0.0);
    const Coordinates map(request.guide, minimum_s, scale_m);
    const Decision start = map.encode(request.guide);
    constexpr double target_s = 2.0;
    constexpr double weight = 0.01;
    const auto quadratic = [](const Decision &times, Decision &gradient) {
        const double displacement_s = times(0) - target_s;
        gradient = Decision::Constant(1, weight * displacement_s);
        return 0.5 * weight * displacement_s * displacement_s;
    };
    Budget budget;
    budget.iterations = 1;
    const auto result = minimize(map, start, budget, quadratic);
    budget.evaluations = 2;
    const auto limited = minimize(map, start, budget, quadratic);
    return result.iterations == 1 && result.evaluations > 2 && result.cost < limited.cost
        && std::abs(result.gradient(0)) <= budget.curvature * std::abs(limited.gradient(0))
        && limited.stop == Stop::Evaluations && limited.evaluations == 2 && limited.decision == start;
}

}  // namespace motion_planner::optimization::comparison
