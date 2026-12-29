#pragma once

#include "planning/curve.hpp"

namespace motion_planner::navigation {

/** @brief 在同一父轨段内参数化分离时间，避免跨越只有 PVAJ 连续的接缝。 */
struct Fork {
    enum Coordinate { Delay, StopX, StopY, StopZ, Count };
    Plan parent;
    double begin_s;
    double width_s;
    double scale_m;

    /** @brief 检查分离区间及三维停点坐标尺度。
     * @return 父轨有效且允许区间至少一个控制周期时为真。
     */
    bool isValid() const {
        return parent && begin_s >= 0 && width_s >= control_period_s && scale_m > 0;
    }

    /** @brief 有界分离偏移，坐标原点在区间中点。
     * @param extra 无量纲时刻与三轴偏移。
     * @return 父轨起算的秒数。
     */
    double offset(const Eigen::VectorXd &extra) const {
        return begin_s + width_s * (1 + std::tanh(extra(Delay))) / 2;
    }

    /** @brief 将分离 PVAJ 和静止停点映射到单段停车样条，直接罚提前分离。
     * @param duration_s 停车持续秒数，与绝对分离时刻相互独立。
     * @param extra 归一化分离与停点坐标。
     * @param[in,out] jet 名义停点和本次映射雅可比，实例内串行调用。
     */
    void operator()(double duration_s, const Eigen::VectorXd &extra,
                    optimization::BoundaryJet<degree> &jet) const {
        (void)duration_s;
        const double elapsed_s = offset(extra);
        const double tangent = std::tanh(extra(Delay));
        const double derivative_s = width_s * (1 - tangent * tangent) / 2;
        jet.value.head = parent->evaluateOffset(elapsed_s);
        jet.value.tail.col(Location) += scale_m * extra.segment<3>(StopX);
        jet.value.cost = time_weight * (begin_s + width_s - elapsed_s);

        // 时间导数由同一侧的 V、A、J、snap 组成，末端保持 VAJ 全零。
        auto &column = jet.columns[Delay];
        column.head.leftCols<Jerk>() = derivative_s * jet.value.head.rightCols<Jerk>();
        column.head.col(Jerk) = derivative_s * parent->snap(elapsed_s);
        column.cost = -time_weight * derivative_s;
        for (int axis = 0; axis < Position::RowsAtCompileTime; ++axis) {
            jet.columns[StopX + axis].tail(axis, Location) = scale_m;
        }
    }
};

/** 局部出口位于最后一条直边的入口。减速段在同一规划窗口内，始终随主段交付。 */
struct LocalExit {
    static constexpr double seed_fraction = 0.8;
    Position direction = Position::Zero();
    double length_m = 0;
    double limit_m_s = 0;

    /** @brief 校验单位切向和可用的停车空间。
     * @return 直边与速度上界均有效时为真。
     */
    bool isValid() const {
        return direction.isUnitary() && length_m > 0 && limit_m_s > 0 &&
               std::isfinite(length_m + limit_m_s);
    }

    /** @brief 以无量纲标量控制出口速度，停车段的时间与 snap 一并反传。
     * @param[in,out] problem 仅包含主段的七次问题，调用时尚未绑定引导时长。
     */
    void bind(Problem &problem) const {
        const double energy_weight = problem.policy.weights.energy;
        const double duration_weight = problem.policy.weights.time;
        problem.boundary = [exit = *this, energy_weight, duration_weight](
            double, const Eigen::VectorXd &extra, optimization::BoundaryJet<degree> &jet) {
            // 速度为五次平滑阶跃的补函数。积分距离 uT/2，snap 平方积分 720u²/T⁵。
            constexpr double snap_factor = 720.0;
            const double phase = std::tanh(extra.head<1>().value());
            const double range = (1 - seed_fraction) * exit.limit_m_s;
            const double speed = seed_fraction * exit.limit_m_s + range * phase;
            const double derivative = range * (1 - phase * phase);
            const double time_s = 2 * exit.length_m / speed;
            const double energy = energy_weight * snap_factor * speed * speed / std::pow(time_s, 5);
            const double time_cost = duration_weight * time_s;
            jet.value.tail.col(Speed) = speed * exit.direction;
            jet.value.cost = time_cost + energy;
            auto &column = jet.columns.front();
            column.tail.col(Speed) = derivative * exit.direction;
            column.cost = (degree * energy - time_cost) * derivative / speed;
        };
    }
};

/** @brief 在对齐的新走廊中预留最后一条直边，冻结段、目标点与风险恢复均不放开。
 * @param[in,out] branch 成功时移出末段，原始路径保留至系数拼接。
 * @param settings 物理限值和巡航速度。
 * @return 有足够转向与减速空间时返回边界映射，否则保持原静止边界。
 */
inline std::optional<LocalExit> splitExit(Branch &branch, const Settings &settings) {
    auto &route = branch.route;
    if (!settings.variable_exit || route.final || route.regions.size() < branch.prefix.regions.size() + 2) {
        return std::nullopt;
    }
    const auto &points = route.guide_m;
    const auto last = points.size() - 1;
    const Position delta = points.back() - points[last - 1];
    const double length_m = delta.norm();
    constexpr double minimum_alignment = 0.9;
    if (length_m < settings.search.edge_m / 2 ||
        delta.normalized().dot((points[last - 1] - points[last - 2]).normalized()) < minimum_alignment) {
        return std::nullopt;
    }

    // 五次速度曲线峰值为 15u/(8T) 和 10u/(√3 T²)，用 T=2d/u 消去时长。
    const double acceleration_limit = std::sqrt(16 * length_m * settings.max_acceleration_m_s2 / 15);
    const double jerk_limit = std::cbrt(4 * std::sqrt(3.0) * length_m * length_m * settings.max_jerk_m_s3 / 10);
    const LocalExit exit{delta.normalized(), length_m,
                         std::min({settings.cruise_m_s, acceleration_limit, jerk_limit})};
    if (!exit.isValid()) {
        return std::nullopt;
    }
    route.guide_m.pop_back();
    route.regions.pop_back();
    return exit;
}

/** @brief 生成并验证出口接续的完整停车段。任一硬限失败均拒绝整条候选。
 * @param[in,out] flight 已生成的主段，成功时恢复原走廊最后一段。
 * @param original 完整分支，末端是零速度停车点。
 * @param head 主段末端的物理 PVAJ。
 * @param policy 原始硬限。
 * @return 通过连续凸包检查并完成拼接时为真。
 */
inline bool appendStop(Flight &flight, const Route &original, const State &head,
                       const optimization::Policy &policy) {
    Problem stop;
    stop.head = head;
    stop.tail.col(Location) = original.guide_m.back();
    stop.policy = policy;
    stop.corridors.push_back(halfSpaces(original.regions.back()));
    const double distance_m = (original.guide_m.back() - head.col(Location)).norm();
    const double speed_m_s = head.col(Speed).norm();
    if (!(speed_m_s > 0)) {
        return false;
    }
    stop.guide.durations_s = Eigen::VectorXd::Constant(1, 2 * distance_m / speed_m_s);
    Problem::Curve curve;
    curve.generate(stop.guide.points_m, head, stop.tail, stop.guide.durations_s);
    if (optimization::verify(stop, curve.normalizedCoefficients(), stop.guide.durations_s,
                             optimization::SolveOptions{}.verification_depth) != optimization::Check::Clear) {
        return false;
    }

    // 两段共用同一世界系 PVAJ，后续对整条曲线按真实时戳连续扫掠。
    flight.exit_speed_m_s = speed_m_s;
    flight.route.guide_m.push_back(original.guide_m.back());
    flight.route.regions.push_back(original.regions.back());
    appendCurve(flight, curve, stop.guide.durations_s);
    return true;
}

}  // namespace motion_planner::navigation
