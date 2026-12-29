#pragma once

#include "planning/flight.hpp"

namespace motion_planner::navigation {

/** 重用结点来自旧轨的实际多项式，时间从新切换点累计，几何与时长仅作初值。 */
struct Prefix {
    Path points_m;
    std::vector<Polytope> regions;
    std::vector<double> durations_s;
    double length_m = 0;
    std::vector<std::size_t> retained_indices;
    Position exit_velocity_m_s = Position::Zero();

    /** @brief 验证前缀的一一绑定，无可重用边时只含切换点。
     * @return 走廊、结点与段数相容且长度有效时为真。
     */
    bool isValid() const {
        return exit_velocity_m_s.allFinite() && points_m.size() == regions.size() + 1 &&
               regions.size() == durations_s.size() && std::isfinite(length_m) && length_m >= 0 &&
               (retained_indices.empty() || retained_indices.back() < regions.size());
    }
};

/** @brief 从旧轨切换时刻起截取带时间的安全引导，并优先复用旧走廊。
 * @param job 有效请求，旧轨和地图在调用期间只读。
 * @param settings 复用距离与最短段时间策略。
 * @param query 真实机体及证据时效。
 * @return 遇到长度、证据或时间边界即停止，未通过的边不会出现在结果中。
 */
Prefix continuation(const Request &job, const Settings &settings, Query query);

/** 引导尚未全部膨胀，只有前缀自带已复核凸域。 */
struct Branch {
    Route route;
    Prefix prefix;
    double detour_m = 0;
    std::optional<std::uint64_t> passage_id = std::nullopt;

    /** @brief 检查剪枝后的世界系引导及剩余分段。
     * @return 至少包含一个待扩展的后缀段，预估等效米数有限时为真。
     */
    bool isValid() const {
        return prefix.isValid() && route.guide_m.size() > prefix.points_m.size() &&
               route.raw_m.size() >= 2 && std::isfinite(detour_m);
    }
};

/** @brief 固定未改动的父轨前缀，按原结点的相对时间精确裁剪。
 * @param job 同任务、未制动且已通过完整扫掠的父轨与未来接续点。
 * @param settings 空间窗口及动力学硬限。
 * @param[in,out] tail 含带时前缀的已认证分支，成功时只剩待优化后缀。
 * @return 固定曲线（末端未停车），无连续可锁定段或调整距离不足时为空。
 */
std::optional<Flight> freezePrefix(const Request &job, const Settings &settings, Branch &tail);

/** @brief 以相对秒数连接裁剪前缀和新优化的后缀，后续须复核整轨。
 * @param prefix 自接续时刻开始的不可变精确切片。
 * @param[in,out] tail 以固定前缀末端 PVAJ 为初值的后缀，成功时写回完整轨迹。
 * @return 接缝连续且轨迹结构合法时为真，误差过大时拒绝交付。
 */
bool prepend(const Flight &prefix, Flight &tail);

/** @brief 从统一接续点生成多个不重复的空间引导，按动力学代理排序。
 * @param job 冻结地图、未来 PVAJ 及本轮搜索截止时刻。
 * @param settings 已验证通道数与搜索配置。
 * @param prefix 已认证的旧轨切片，允许仅含起点。
 * @param[in,out] stages 累计搜索、剪枝及比较统计。
 * @return 已按等效绕行米数排序的候选，超时且无可用路径时为空。
 */
std::vector<Branch> branches(const Request &job, const Settings &settings,
                             const Prefix &prefix, Stages &stages);

/** @brief 按包含关系共享凸域，跨轮按新时域重新认证。
 * @param job 冻结请求与单调截止时刻。
 * @param settings 走廊和机体配置。
 * @param[in,out] branch 输入已简化路径，成功后绑定凸域并截断被剪枝的旧时长。
 * @param[in,out] cache 本轮独占的未剪枝走廊，不得跨作业继承。
 * @param[in,out] stages 统计走廊重用和剪枝。
 * @return 完整绑定返回真，超时或任意弦失败时丢弃当前分支。
 */
bool inflateBranch(const Request &job, const Settings &settings, Branch &branch,
                   std::vector<Route> &cache, Stages &stages);

/** @brief 统计一段单调计时的毫秒数。
 * @param start 阶段开始的单调时钟。
 * @return 从阶段开始至本次调用的毫秒数。
 */
inline double elapsedMs(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

}  // namespace motion_planner::navigation
