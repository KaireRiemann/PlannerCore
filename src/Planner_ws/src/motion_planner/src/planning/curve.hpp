#pragma once

#include "planning/continuation.hpp"
#include "optimization/solver/verified.hpp"

namespace motion_planner::navigation {

using Problem = optimization::Problem<degree>;

/** @brief 在线归一化代价与运动硬限，停车和普通轨迹共享同一物理模型。
 * @param settings 已校验的米、秒制运行参数。
 * @return 七次最小 snap 问题使用的独立策略副本。
 */
inline optimization::Policy dynamics(const Settings &settings) {
    optimization::Policy policy;
    policy.speed_m_s = settings.max_speed_m_s;
    policy.acceleration_m_s2 = settings.max_acceleration_m_s2;
    policy.jerk_m_s3 = settings.max_jerk_m_s3;
    policy.weights.energy = settings.snap_weight;
    policy.weights.time = time_weight;
    // 以一段巡航时间的代价为基准，抑制反复热启动后内点挤在一起或大幅偏离引导。
    const double segment_cost = policy.weights.time * settings.search.edge_m / settings.cruise_m_s;
    policy.weights.attraction = segment_cost / (settings.search.edge_m * settings.search.edge_m);
    constexpr double ratio_weight_fraction = 0.05;
    policy.weights.time_ratio = segment_cost * ratio_weight_fraction;

    // 导数残差为平方范数之差，按各阶物理上限平方归一罚重。
    constexpr double motion_weight = 1500.0;
    constexpr double position_weight = 2e4;
    const auto bounds = policy.limitsSquared();
    policy.weights.penalty[Location] = position_weight;
    for (int rank = Speed; rank < optimization::RankCount; ++rank) {
        policy.weights.penalty[rank] = motion_weight / bounds[rank];
    }
    return policy;
}

/** @brief 将参考点闭盒转换为世界系外法向半空间，不重复膨胀机体。
 * @param region 已证实的单段安全凸域，单位米。
 * @return 后端位置约束，值持有各平面。
 */
inline optimization::Corridor halfSpaces(const Polytope &region) {
    const auto &box = region.bounds;
    optimization::Corridor planes;
    for (int axis = 0; axis < Position::RowsAtCompileTime; ++axis) {
        planes.push_back({Position::Unit(axis), -box.upper_m(axis)});
        planes.push_back({-Position::Unit(axis), box.lower_m(axis)});
    }
    for (const auto &cut : region.cuts) {
        planes.push_back({cut.normal, -cut.limit_m});
    }
    return planes;
}

/** @brief 按相对时长追加已认证样条，主段和停车段使用同一系数与凸包提取方式。
 * @param[in,out] flight 仅在构造期间独占写入，已有片段的时间轴保持不变。
 * @param curve 本次追加的世界系样条，仅借用至返回。
 * @param durations_s 与样条分段逐一对应的物理时长（秒）。
 */
inline void appendCurve(Flight &flight, const Problem::Curve &curve, const Eigen::VectorXd &durations_s) {
    // 保存相对秒数，避免从两个大时间戳相减恢复小段时长。
    const optimization::Operators extraction(degree, optimization::Position, 0);
    double elapsed_s = flight.ends_s.empty() ? 0.0 : flight.ends_s.back();
    for (optimization::Index piece = 0; piece < durations_s.size(); ++piece) {
        elapsed_s += durations_s(piece);
        flight.ends_s.push_back(elapsed_s);
        const auto &coefficients = curve.normalizedCoefficients()[piece];
        flight.coefficients.push_back(coefficients);
        const optimization::Points polygon = extraction.tree.front() * coefficients;
        auto &controls = flight.polygons.emplace_back();
        for (int row = 0; row <= degree; ++row) {
            controls[row] = polygon.row(row).transpose();
        }
    }
}

/** @brief 保存精确执行系数和地图复核需要的七次 Bernstein 控制点。
 * @param request 同一任务与切换时间。
 * @param route 安全走廊和前端路径，转移给候选。
 * @param curve 已生成的已证样条，仅借用至系数提取完成。
 * @param state 已按原始硬限复核的解。
 * @param iterations 求解步数。
 * @param braking 是否为当前时刻接管的制动段。
 * @param prefix 已复用的引导和走廊统计，停车段为空前缀。
 * @return 自持有的计划，发布前仅由当前线程填充备份。
 */
inline std::shared_ptr<Flight> bake(const Request &request, Route route, const Problem::Curve &curve,
                                    const optimization::Variables &state,
                                    int iterations, bool braking, const Prefix &prefix) {
    auto flight = std::make_shared<Flight>();
    flight->start_s = request.switch_s;
    flight->parent = request.parent;
    flight->generation = request.generation;
    flight->route = std::move(route);
    flight->iterations = iterations;
    flight->braking = braking;
    flight->reused_edges = static_cast<int>(prefix.regions.size());
    flight->reused_boxes = static_cast<int>(prefix.retained_indices.size());

    appendCurve(*flight, curve, state.durations_s);
    return flight;
}

}  // namespace motion_planner::navigation
