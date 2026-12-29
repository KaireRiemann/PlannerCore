#pragma once

#include "frontend/search/local_route.hpp"

namespace motion_planner::navigation {

/** @brief 计算出边起点到已有通道的紧支撑惩罚，只影响寻路代价，不改变物理路程。
 * @param point_m 世界系格点（米）。
 * @param paths_m 同一接续点出发的已简化路径，各含至少两个点。
 * @param radius_m 搜索影响半径（米），必须为正。
 * @return 分支重合权重之和，路径首尾单独降权，空集合返回零。
 */
double overlapWeight(const Position &point_m, const std::vector<Path> &paths_m, double radius_m);

/** @brief 沿公共弧长检查横向分离和阻断，仅用于通道关联，不能作为安全证书。
 * @param map 当前冻结快照。
 * @param query 机体包络和检查截止时刻。
 * @param first_m 第一条世界系折线（米）。
 * @param second_m 第二条世界系折线（米），起点与第一条相同。
 * @return 同一弧长上的两点分离且机体连线明确命中时为真，未知不构成换道证据，不证明严格不同伦。
 */
bool separated(const MapView &map, const Query &query, const Path &first_m, const Path &second_m);

/** @brief 在已知通道首个受阻点至可复用尾段之间补搜，保持两侧未变的公共边。
 * @param map 同一版本静态地图，调用期间只读。
 * @param query 覆盖修复时刻的机体包络。
 * @param options 整条路径的几何与节点预算。
 * @param deadline 单调时钟的局部截止时间。
 * @param[in,out] route 原世界系引导，成功时替换中间受阻段并重新进行可见性剪枝。
 * @return 缺口完全接通时为真。无可用尾段、预算不足或只能局部逼近时拒绝。
 */
bool repairPassage(const MapView &map, const Query &query, const SearchOptions &options,
                   Clock::time_point deadline, Route &route);

}  // namespace motion_planner::navigation
