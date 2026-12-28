#include "planning/continuation.hpp"

namespace motion_planner::navigation {
namespace {

/** @brief 独立计量搜索和凸域扩张，失败时包含已消耗的预算。
 * @param job 本轮冻结输入。
 * @param options 扣除已复用距离后的搜索限制。
 * @param start_m 已有引导末端，世界系米。
 * @param query 本次尝试的空间包络。
 * @param body_m 真实机体半边长（米），搜索余量不重复膨胀。
 * @param[in,out] stages 后台计时累计。
 * @return 仅包含新增引导和走廊，无进展或未证实时为空。
 */
std::optional<Route> tail(const Request &job, const SearchOptions &options, const Position &start_m,
                          const Query &query, double body_m, Stages &stages) {
    const auto &map = *job.sample->view;
    const auto start = Clock::now();
    auto path = search(map, query, start_m, job.goal_m, options, job.deadline);
    stages.search_ms += elapsedMs(start);
    if (!path || !path->isValid() || Clock::now() >= job.deadline) {
        return std::nullopt;
    }

    // 搜索的折线只有完成凸域验证后才可交给后端。
    const auto build = Clock::now();
    Route result;
    result.raw_m = std::move(path->points_m);
    result.expanded = path->expanded;
    result.final = path->final;
    const bool valid = buildCorridor(map, query, options, result, body_m);
    stages.corridor_ms += elapsedMs(build);
    if (!valid) {
        return std::nullopt;
    }
    return result;
}
}  // namespace

Prefix continuation(const Request &job, const Settings &settings, Query query) {
    Prefix prefix;
    prefix.points_m.push_back(job.head.col(Location));
    if (!job.previous || job.previous->generation != job.generation || job.previous->braking) {
        return prefix;
    }
    const auto &old = *job.previous;
    const auto &map = *job.sample->view;
    const double limit_m = std::min(settings.reuse_m, settings.search.horizon_m - settings.search.edge_m);
    double previous_s = job.switch_s;

    // 以空间边长和剩余复用长度裁剪。短残段并入下一段，旧停车点不作中继。
    const double min_span_s = std::max(handoff_guard_s, map.resolutionM() / settings.cruise_m_s);
    const double min_edge_m = map.resolutionM() / 2;
    const double skip_m = std::min(map.resolutionM(), settings.cruise_m_s * settings.replan_s);
    double terminal_s = old.start_s + old.ends_s.back();
    if (job.reuse_until_s) {
        terminal_s = std::min(terminal_s, *job.reuse_until_s - handoff_guard_s);
    }
    for (std::size_t piece = 0; piece + 1 < old.ends_s.size(); ++piece) {
        const double end_s = std::min(terminal_s, old.start_s + old.ends_s[piece]);
        if (end_s - previous_s < min_span_s) {
            continue;
        }
        const double available_m = std::min(settings.search.edge_m, limit_m - prefix.length_m);
        if (available_m < min_edge_m || Clock::now() >= job.deadline) {
            break;
        }

        // 旧结点过远时二分实际多项式，绝不以弦上插值代替同戳运动状态。
        const auto &from = prefix.points_m.back();
        double stamp_s = end_s;
        if ((old.evaluate(end_s).col(Location) - from).norm() > available_m) {
            double upper_s = end_s;
            stamp_s = previous_s;
            while (upper_s - stamp_s > control_period_s) {
                const double middle_s = (upper_s + stamp_s) / 2;
                if ((old.evaluate(middle_s).col(Location) - from).norm() <= available_m) {
                    stamp_s = middle_s;
                } else {
                    upper_s = middle_s;
                }
            }
        }
        const Position point = old.evaluate(stamp_s).col(Location);
        const double edge_m = (point - from).norm();
        if (edge_m < skip_m || stamp_s - previous_s < min_span_s) {
            continue;
        }

        // 不将正在远离任务目标的整段折返反复传给后续搜索，仍严格保持切换点 PVAJ。
        const double retreat_m = (point - job.goal_m).norm() - (from - job.goal_m).norm();
        if (retreat_m > map.resolutionM()) {
            break;
        }

        // 证据必须覆盖旧引导的使用时刻。优化改变时长后仍会按新时间逐段复核。
        query.until_ns = static_cast<std::uint64_t>(std::ceil(stamp_s * ns_per_s));
        const auto &box = old.route.regions[piece];
        if (box.contains(from) && box.contains(point) && map.certifies(box, query)) {
            prefix.regions.push_back(box);
            ++prefix.retained;
        } else {
            const auto repaired = map.inflatePolytope(from, point, settings.search.expansion_m, query,
                                                       settings.search.ciri_iterations);
            if (!repaired) {
                break;
            }
            prefix.regions.push_back(*repaired);
        }
        prefix.length_m += edge_m;
        prefix.points_m.push_back(point);
        prefix.durations_s.push_back(stamp_s - previous_s);
        previous_s = stamp_s;
        prefix.exit_velocity_m_s = old.evaluate(stamp_s).col(Speed);
        if (stamp_s < end_s || end_s >= terminal_s) {
            break;
        }
    }
    return prefix;
}

std::optional<Route> extend(const Request &job, const Settings &settings,
                            const Prefix &prefix, Stages &stages) {
    if (!prefix.isValid()) {
        return std::nullopt;
    }
    auto options = settings.search;
    options.horizon_m -= prefix.length_m;
    const auto &incoming = job.head.col(Speed);
    if (prefix.points_m.size() > 1) {
        options.forward = (prefix.points_m.back() - prefix.points_m[prefix.points_m.size() - 2]).normalized();
    } else if (incoming.norm() > settings.tolerance_m_s) {
        options.forward = incoming.normalized();
    }
    const auto &start_m = prefix.points_m.back();

    // 回程时旧自由格在切换点仍可能有效，却会在远端使用前过期。
    // 搜索预留巡航与加减速时间，最终仍按各段实际结束时间检查。
    const double ramp_s = settings.cruise_m_s / settings.max_acceleration_m_s2;
    const double travel_s = settings.search.horizon_m / settings.cruise_m_s + ramp_s;
    const double evidence_budget_s = settings.evidence_s - settings.timeout_s - settings.lead_s;
    const double until_s = job.switch_s + std::min(evidence_budget_s, travel_s);
    Query query{static_cast<std::uint64_t>(std::ceil(until_s * ns_per_s)),
                static_cast<std::uint64_t>(settings.evidence_s * ns_per_s),
                settings.half_extent_m + settings.search_margin_m};
    auto route = tail(job, options, start_m, query, settings.half_extent_m, stages);
    if (!route && settings.search_margin_m > 0.0) {
        query.half_extent_m = settings.half_extent_m;
        route = tail(job, options, start_m, query, settings.half_extent_m, stages);
    }
    if (!route || prefix.regions.empty()) {
        return route;
    }

    // 前缀末端与搜索首点共用一个结点。
    route->raw_m.insert(route->raw_m.begin(), prefix.points_m.begin(), prefix.points_m.end() - 1);
    route->guide_m.insert(route->guide_m.begin(), prefix.points_m.begin(), prefix.points_m.end() - 1);
    route->regions.insert(route->regions.begin(), prefix.regions.begin(), prefix.regions.end());
    return route;
}

}  // namespace motion_planner::navigation
