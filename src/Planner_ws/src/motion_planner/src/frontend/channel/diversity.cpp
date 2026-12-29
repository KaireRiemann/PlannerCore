#include "frontend/channel/diversity.hpp"
#include <algorithm>

namespace motion_planner::navigation {
namespace {

/** @brief 顺序推进折线游标，重复点不计入距离。
 * @param path_m 世界系有序折线（米）。
 * @param distance_m 从共同起点开始的非负距离（米），调用间单调递增。
 * @param[in,out] edge 当前边的起点下标。
 * @param[in,out] begin_m 当前边起点的累计弧长（米）。
 * @return 对应插值位置，超过折线末端时为空。
 */
std::optional<Position> along(const Path &path_m, double distance_m, std::size_t &edge, double &begin_m) {
    while (edge + 1 < path_m.size()) {
        const Position delta_m = path_m[edge + 1] - path_m[edge];
        const double length_m = delta_m.norm();
        if (length_m > 0 && distance_m <= begin_m + length_m) {
            return path_m[edge] + delta_m * ((distance_m - begin_m) / length_m);
        }
        begin_m += length_m;
        ++edge;
    }
    return std::nullopt;
}

}  // namespace

double overlapWeight(const Position &point_m, const std::vector<Path> &paths_m, double radius_m) {
    double total = 0;
    const double range_squared = radius_m * radius_m;
    for (const auto &path : paths_m) {
        if (path.size() < 2) {
            continue;
        }
        // 按折线最近点计算，重采样不会重复计权。共享入口及出口仍可穿越。
        double nearest_squared = range_squared;
        for (std::size_t edge = 1; edge < path.size(); ++edge) {
            const Position offset = point_m - path[edge - 1];
            const Position delta = path[edge] - path[edge - 1];
            const double length_squared = delta.squaredNorm();
            if (length_squared > 0) {
                const double phase = std::clamp(offset.dot(delta) / length_squared, 0.0, 1.0);
                nearest_squared = std::min(nearest_squared, (offset - phase * delta).squaredNorm());
            }
        }
        const double end_squared = std::min((point_m - path.front()).squaredNorm(),
                                            (point_m - path.back()).squaredNorm());
        total += (1 - nearest_squared / range_squared) * std::min(1.0, end_squared / range_squared);
    }
    return total;
}

bool separated(const MapView &map, const Query &query, const Path &first_m, const Path &second_m) {
    std::size_t first_edge = 0;
    std::size_t second_edge = 0;
    double first_begin_m = 0;
    double second_begin_m = 0;
    const double step_m = map.resolutionM();
    const double width_m = std::max(step_m, 2 * query.half_extent_m);

    // 只检查双方均走过的路程，延长同一通道本身不算换道。
    for (double distance_m = step_m; ; distance_m += step_m) {
        const auto first = along(first_m, distance_m, first_edge, first_begin_m);
        const auto second = along(second_m, distance_m, second_edge, second_begin_m);
        if (!first || !second) {
            return false;
        }
        if ((*first - *second).norm() >= width_m &&
            map.checkSegment(*first, *second, query) == Verdict::Blocked) {
            return true;
        }
    }
}

}  // namespace motion_planner::navigation
