#pragma once

#include <boundary_mapping/map_view.hpp>
#include <atomic>
#include <memory>
#include <chrono>
#include <cmath>

namespace motion_planner::navigation {

using mapping::planning::Box;
using mapping::planning::Polytope;
using mapping::planning::MapView;
using mapping::planning::Position;
using mapping::planning::Query;
using mapping::planning::Verdict;
using Path = std::vector<Position>;
using Clock = std::chrono::steady_clock;

struct SearchOptions {
    double horizon_m = 15.0;
    double edge_m = 2.5;
    double expansion_m = 1.5;
    int nodes = 4000;
    int coarse_stride = 2;
    int ciri_iterations = 2;
    // 仅在补充搜索中使用，基础搜索保持原始距离权重。
    std::vector<Path> avoid_m;
    Position forward = Position::Zero();
    std::shared_ptr<const std::atomic_bool> cancellation;

    /** @brief 查询本轮作业的取消信号，独立作业可不绑定。
     * @return 请求被风险或新任务抢占时为真。
     */
    bool cancelled() const {
        return cancellation && cancellation->load(std::memory_order_relaxed);
    }

    /** @brief 校验局部搜索距离、盒扩张量及展开预算。
     * @return 所有输入有限且单边不长于规划范围时为真。
     */
    bool isValid() const {
        return std::isfinite(horizon_m) && edge_m > 0 && edge_m <= horizon_m &&
               std::isfinite(expansion_m) && expansion_m > 0 && nodes > 0 &&
               coarse_stride >= 1 && ciri_iterations >= 1 && forward.allFinite();
    }
};

struct SearchPath {
    Path points_m;
    int expanded = 0;
    bool final = false;

    /** @brief 检查搜索结果包含至少一条世界系边。
     * @return 节点数合法且端点有限时为真。
     */
    bool isValid() const {
        return expanded >= 0 && points_m.size() >= 2 &&
               points_m.front().allFinite() && points_m.back().allFinite();
    }
};

struct Route {
    Path raw_m;
    Path guide_m;
    std::vector<Polytope> regions;
    int expanded = 0;
    bool final = false;

    /** @brief 校验局部引导和按边绑定的凸域。
     * @return 首尾一致且全部边均有走廊时为真。
     */
    bool isValid() const {
        return raw_m.size() >= 2 && guide_m.size() >= 2 && guide_m.size() == regions.size() + 1 &&
               raw_m.front() == guide_m.front() && raw_m.back() == guide_m.back() && expanded >= 0;
    }
};

/** @brief 从实际切换点搜索已知空闲路径，超出感知窗时保留全局目标。
 * @param map 单次搜索借用的冻结地图。
 * @param query 含机体和证据寿命的查询。
 * @param start_m 世界系切换点（米）。
 * @param goal_m 世界系最终目标（米），可在窗口外。
 * @param options 路径长度和搜索预算。
 * @param deadline 单调时钟截止时刻。
 * @return 直达、局部接力或绕行路线，无已证实进展、超时或无解时为空。
 */
std::optional<SearchPath> search(const MapView &map, const Query &query, const Position &start_m,
                            const Position &goal_m, const SearchOptions &options, Clock::time_point deadline);

/** @brief 对有序折点求最短可见子序列，按种子长度等分，尚未膨胀。
 * @param map 同一只读快照。
 * @param query 世界系机体包络及使用时刻。
 * @param options 已校验搜索几何限制。
 * @param[in,out] route 输入原始折线，成功写入米制引导并清除旧走廊。
 * @return 存在完整可见链时为真，失败时不得使用部分引导。
 */
bool simplify(const MapView &map, const Query &query, const SearchOptions &options, Route &route);

/** @brief 对已认证凸域链剪枝，首尾不变，修改后必须重新分时。
 * @param[in,out] route 世界系折线与一一绑定的凸域，非法输入保持原样。
 * @param radius_m 新接点的公共净空半径（米），仅对正值执行。
 * @param edge_m 允许的最大新边长（米）。
 */
void shortcutCorridors(Route &route, double radius_m, double edge_m);

/** @brief 从已检路径提取引导边并构造凸走廊。
 * @param map 本次规划的冻结地图。
 * @param query 包络与时效约束。
 * @param options 边长与扩张量。
 * @param[in,out] route 输入非空搜索结果，成功后逐段绑定走廊，失败时丢弃。
 * @param body_m 物理机体半边长（米），不重复扣除搜索的重叠余量。
 * @return 每段完整验证才为真。
 */
bool buildCorridor(const MapView &map, const Query &query, const SearchOptions &options, Route &route,
                   double body_m);

}  // namespace motion_planner::navigation
