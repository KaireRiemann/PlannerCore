#pragma once
#include "frontend/guide.hpp"

namespace forest {
struct Mission {
    std::size_t start = 0;
    std::size_t goal = 0;

    /** @brief 校验同图端点索引。
     * @param count 顶点数。
     * @return 两端合法且不重合时为真。
     */
    bool isValid(std::size_t count) const {
        return start < count && goal < count && start != goal;
    }
};

/** 单代静态图，索引只在当前图内有效。 */
class Roadmap {
    std::vector<std::vector<std::size_t>> edges_;
    nav::Path points_m_;

    /** @brief 非负加权 Dijkstra，返回真实端点间的完整节点序列。
     * @param mission 已检任务。
     * @param bias 每节点非负附加无量纲权。
     * @return 从起点到目标的序列，连通性不符抛异常。
     */
    std::vector<std::size_t> shortest(Mission mission, const std::vector<double> &bias) const;

public:
    /** @brief 沿世界格点扩展机体可达分量，逐边连续检查。
     * @param map 冻结地图。
     * @param body 物理机体与证据时间。
     * @param origin 世界系传感器原点（米），格点对齐后不可用则拒绝。
     */
    Roadmap(const nav::MapView &map, const nav::Query &body, const nav::Position &origin);

    /** @brief 固定方向配对，从连通分量选取跨局部时域的任务，不看走廊或优化结果。
     * @return 不重复的无向任务，每对端点相距严格大于局部距离上限。
     */
    std::vector<Mission> missions() const;

    /** @brief 在相同证据下对已选路径邻域施加软绕行代价，生成备选折线。
     * @param map 建图时的冻结地图。
     * @param body 原机体查询。
     * @param mission 当前图上的任务。
     * @param count 规划尝试次数，首条为无偏最短路。
     * @return 世界系已扫掠折线，去重后可能少于尝试次数。
     */
    std::vector<nav::Path> seeds(const nav::MapView &map, const nav::Query &body,
                                 Mission mission, int count) const;
};
}
