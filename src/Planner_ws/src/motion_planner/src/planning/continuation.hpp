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

/** @brief 从已验证前缀末端搜索剩余路程，生成新增走廊。
 * @param job 有效规划请求。
 * @param settings 搜索限制和包络。
 * @param[in,out] prefix 剪枝后仅保留未变的前缀，起于切换点的引导，可仅含起点。
 * @param[in,out] stages 累计搜索和走廊耗时，单位毫秒。
 * @return 已绑定的完整引导，未取得可行后缀时为空。
 */
std::optional<Route> extend(const Request &job, const Settings &settings,
                            Prefix &prefix, Stages &stages);

/** @brief 统计一段单调计时的毫秒数。
 * @param start 阶段开始的单调时钟。
 * @return 从阶段开始至本次调用的毫秒数。
 */
inline double elapsedMs(Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

}  // namespace motion_planner::navigation
