#include "frontend/search/local_route.hpp"
#include <algorithm>

namespace motion_planner::navigation {
namespace {

/** @brief 将直线参数限制到内缩半空间，平行且在外侧时拒绝。
 * @param normal 单位外法向。
 * @param limit_m 内缩后的最大投影（米）。
 * @param from 世界系起点（米）。
 * @param delta 世界系整条弦向量（米）。
 * @param[in,out] lower 公共区间左端，归一化弦长。
 * @param[in,out] upper 公共区间右端，归一化弦长。
 * @return 区间仍有正长度时为真。
 */
bool clip(const Position &normal, double limit_m, const Position &from, const Position &delta,
          double &lower, double &upper) {
    const double room_m = limit_m - normal.dot(from);
    const double slope_m = normal.dot(delta);
    if (slope_m == 0) {
        return room_m >= 0;
    }
    if (slope_m > 0) {
        upper = std::min(upper, room_m / slope_m);
    } else {
        lower = std::max(lower, room_m / slope_m);
    }
    return upper > lower;
}

/** @brief 寻找两个非相邻凸域之间同时容纳净空球的直线接力点。
 * @param route 已逐域认证的折线。
 * @param first 保留的前一凸域下标。
 * @param last 保留的后一凸域下标。
 * @param radius_m 公共球最小半径（米）。
 * @param edge_m 每条新边的长度上限（米）。
 * @return 可直穿两域时返回世界系接力点，接触、退化或超长则为空。
 */
std::optional<Position> bridge(const Route &route, std::size_t first, std::size_t last,
                               double radius_m, double edge_m) {
    const auto &from = route.guide_m[first];
    const auto &end = route.guide_m[last + 1];
    const Position delta = end - from;
    const double length_m = delta.norm();
    if (length_m <= 2 * radius_m || length_m > 2 * edge_m) {
        return std::nullopt;
    }
    double lower = std::max(radius_m / length_m, 1 - edge_m / length_m);
    double upper = 1 - lower;

    // 共同点留在两组内缩面里。凸性保证新边各自完全落在原已证实走廊内。
    for (const auto index : {first, last}) {
        const auto &region = route.regions[index];
        for (int axis = 0; axis < Position::RowsAtCompileTime; ++axis) {
            const auto unit = Position::Unit(axis);
            if (!clip(unit, region.bounds.upper_m(axis) - radius_m, from, delta, lower, upper) ||
                !clip(-unit, -region.bounds.lower_m(axis) - radius_m, from, delta, lower, upper)) {
                return std::nullopt;
            }
        }
        for (const auto &plane : region.cuts) {
            if (!clip(plane.normal, plane.limit_m - radius_m, from, delta, lower, upper)) {
                return std::nullopt;
            }
        }
    }
    return from + std::clamp(0.5, lower, upper) * delta;
}

}  // namespace

void shortcutCorridors(Route &route, double radius_m, double edge_m) {
    if (!route.isValid() || !(radius_m > 0 && edge_m > 0)) {
        return;
    }
    // 先尝试跨度最大的跳接，再沿直弦二分扩大公共球，避免新节点压在交叠边界。
    for (std::size_t first = 0; first + 2 < route.regions.size(); ++first) {
        for (std::size_t last = route.regions.size() - 1; last > first + 1; --last) {
            const auto point = bridge(route, first, last, radius_m, edge_m);
            if (!point) {
                continue;
            }
            constexpr int refinements = 6;
            double lower_m = radius_m;
            double upper_m = edge_m / 2;
            Position joint_m = *point;
            for (int step = 0; step < refinements && upper_m > lower_m; ++step) {
                const double trial_m = (lower_m + upper_m) / 2;
                const auto wider = bridge(route, first, last, trial_m, edge_m);
                if (wider) {
                    joint_m = *wider;
                    lower_m = trial_m;
                } else {
                    upper_m = trial_m;
                }
            }
            route.guide_m[first + 1] = joint_m;
            route.guide_m.erase(route.guide_m.begin() + first + 2, route.guide_m.begin() + last + 1);
            route.regions.erase(route.regions.begin() + first + 1, route.regions.begin() + last);
            break;
        }
    }
}

}  // namespace motion_planner::navigation
