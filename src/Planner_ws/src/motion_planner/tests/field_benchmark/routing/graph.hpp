#pragma once
#include "routing/neighborhood.hpp"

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
     * @param[in,out] cache 可空非拥有缓存，仅构造期间借用。为空则每条边重新扫掠。
     */
    Roadmap(const nav::MapView &map, const nav::Query &body, const nav::Position &origin,
            EdgeCache *cache = nullptr);

    /** @brief 验证增量图在同一帧的顶点、编号及完整邻接序列。
     * @param other 同一地图和起点的全量基准。
     * @return 所有数据逐项一致时为真。
     */
    bool matches(const Roadmap &other) const {
        return points_m_ == other.points_m_ && edges_ == other.edges_;
    }

    /** @brief 查询可达分量规模。
     * @return 顶点数。
     */
    std::size_t size() const {
        return points_m_.size();
    }

    /** @brief 以有向边为搜索状态，让拐角的速度变化参与选路。
     * @param mission 当前图内的固定起终点。
     * @param speed_m_s 名义前进速度上限（米每秒）。
     * @param acceleration_m_s2 参考加速度上限。
     * @param jerk_m_s3 参考加加速度上限。
     * @return 世界系格点路径（米），不可达或非法输入抛异常。代理代价不作动力学证明。
     */
    nav::Path turningPath(Mission mission, double speed_m_s, double acceleration_m_s2,
                          double jerk_m_s3) const;

    /** @brief 按精确世界系端点查找对应任务，不向可达点吸附。
     * @param start_m 原起点（米）。
     * @param goal_m 原终点（米）。
     * @return 两点均存在时的任务，任一端点缺失则为空。
     */
    std::optional<Mission> locate(const nav::Position &start_m, const nav::Position &goal_m) const;

    /** @brief 将非格点接管位置接回当前可达分量，终点保持不变。
     * @param map 同一帧冻结证据。
     * @param body 生成图时的机体查询。
     * @param start_m 非零边界的世界系实际位置（米）。
     * @param goal_m 原固定世界格点终点（米）。
     * @param count 最大分支数。
     * @return 重新扫掠的完整折线，端点无证或局部无法接入时为空。
     */
    std::vector<nav::Path> reconnect(const nav::MapView &map, const nav::Query &body,
                                     const nav::Position &start_m, const nav::Position &goal_m,
                                     int count) const;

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
