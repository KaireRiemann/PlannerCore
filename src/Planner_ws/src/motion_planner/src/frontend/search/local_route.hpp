#pragma once

#include <boundary_mapping/map_view.hpp>
#include <chrono>
#include <cmath>

namespace motion_planner::navigation {

using mapping::planning::Box;
using mapping::planning::MapView;
using mapping::planning::Position;
using mapping::planning::Query;
using mapping::planning::Verdict;
using Path = std::vector<Position>;
using Clock = std::chrono::steady_clock;

struct SearchOptions {
    double horizon_m = 5.0;
    double edge_m = 1.6;
    double expansion_m = 0.65;
    int nodes = 4000;

    /** @brief 校验局部搜索距离、盒扩张量及展开预算。
     * @return 所有输入有限且单边不长于规划范围时为真。
     */
    bool isValid() const {
        return std::isfinite(horizon_m) && edge_m > 0 && edge_m <= horizon_m &&
               std::isfinite(expansion_m) && expansion_m > 0 && nodes > 0;
    }
};

struct Route {
    Path raw_m;
    Path guide_m;
    std::vector<Box> boxes;
    int expanded = 0;
    bool final = false;

    /** @brief 校验局部引导和按边绑定的闭盒。
     * @return 首尾一致且全部边均有走廊时为真。
     */
    bool isValid() const {
        return raw_m.size() >= 2 && guide_m.size() >= 2 && guide_m.size() == boxes.size() + 1 &&
               raw_m.front() == guide_m.front() && raw_m.back() == guide_m.back() && expanded >= 0;
    }
};

/** @brief 从实际切换点搜索已知空闲路径，超出感知窗时保留全局目标。
 * @param map 单次搜索借用的冻结地图。
 * @param query 含机体和证据寿命的查询。
 * @param start_m 世界系切换点（米）。
 * @param goal_m 世界系最终目标（米），可在窗口外。
 * @param options 路径与走廊限制。
 * @param deadline 单调时钟截止时刻。
 * @return 直达、局部接力或绕行路线，无已证实进展、超时或无解时为空。
 */
std::optional<Route> search(const MapView &map, const Query &query, const Position &start_m,
                            const Position &goal_m, const SearchOptions &options, Clock::time_point deadline);

}  // namespace motion_planner::navigation
