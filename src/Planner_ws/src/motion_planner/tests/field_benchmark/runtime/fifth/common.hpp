#pragma once
#include "planning/flight.hpp"
#include "io/replay.hpp"

namespace forest::fifth {
constexpr int repeats = 3;
constexpr int branches = 3;
constexpr int per_branch = 200;
constexpr double reserve_m = 0.020;
constexpr int first_frame = 10;
constexpr int second_frame = 34;

/** @brief 从物理规格构造当前帧查询，额外包络每轴只加一次。
 * @param map 冻结地图。
 * @param extra_m 额外非负半边长（米）。
 * @return 带证据时刻的机体查询，非法输入拒绝。
 */
inline nav::Query envelope(const nav::MapView &map, double extra_m) {
    const nav::Settings settings;
    const auto age_ns = static_cast<std::uint64_t>(settings.evidence_s * nav::ns_per_s);
    const nav::Query query{map.stampNs(), age_ns, settings.half_extent_m + extra_m};
    if (!(extra_m >= 0) || !query.isValid()) {
        throw std::invalid_argument("invalid vehicle envelope");
    }
    return query;
}

/** @brief 取串行阶段的单调耗时。
 * @param start 本进程单调起点。
 * @return 毫秒数。
 */
inline double elapsed(nav::Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(nav::Clock::now() - start).count();
}
}
