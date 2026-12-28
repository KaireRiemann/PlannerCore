#include "planning/continuation.hpp"

namespace motion_planner::navigation {
namespace {

/** @brief 使用当前地图重验已有整盒。前一个短段被合并后需要重新确认两端均在盒中。
 * @param box 旧走廊的参考点范围，单位米。
 * @param point_m 世界系参考点，米。
 * @return 位于闭盒内时为真。
 */
bool contains(const Box &box, const Position &point_m) {
    return (point_m.array() >= box.lower_m.array()).all() &&
           (point_m.array() <= box.upper_m.array()).all();
}

/** @brief 独立计量搜索和六面扩张，失败时包含已消耗的预算。
 * @param job 本轮冻结输入。
 * @param options 扣除已复用距离后的搜索限制。
 * @param start_m 已有引导末端，世界系米。
 * @param query 本次尝试的空间包络。
 * @param[in,out] stages 后台计时累计。
 * @return 仅包含新增引导和走廊，无进展或未证实时为空。
 */
std::optional<Route> tail(const Request &job, const SearchOptions &options, const Position &start_m,
                          const Query &query, Stages &stages) {
    const auto &map = *job.sample->view;
    const auto start = Clock::now();
    auto path = search(map, query, start_m, job.goal_m, options, job.deadline);
    stages.search_ms += elapsedMs(start);
    if (!path || !path->isValid() || Clock::now() >= job.deadline) {
        return std::nullopt;
    }

    // 搜索的折线只有完成盒验证后才可交给后端。
    const auto build = Clock::now();
    Route result;
    result.raw_m = std::move(path->points_m);
    result.expanded = path->expanded;
    result.final = path->final;
    const bool valid = buildCorridor(map, query, options, result);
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

    // 跳过即将结束的微小残段，避免高阶导数在短网格中过度放大。旧停车点不作中继。
    for (std::size_t piece = 0; piece + 1 < old.ends_s.size(); ++piece) {
        const double stamp_s = old.start_s + old.ends_s[piece];
        if (stamp_s - previous_s < 2.0 * settings.lead_s) {
            continue;
        }
        if ((job.reuse_until_s && stamp_s >= *job.reuse_until_s) || Clock::now() >= job.deadline) {
            break;
        }
        const Position point = old.evaluate(stamp_s).col(Location);
        const auto &from = prefix.points_m.back();
        const double edge_m = (point - from).norm();
        if (edge_m > settings.search.edge_m || prefix.length_m + edge_m > limit_m ||
            edge_m < map.resolutionM() / 2.0) {
            break;
        }

        // 证据必须覆盖旧引导的使用时刻。优化改变时长后仍会按新时间逐段复核。
        query.until_ns = static_cast<std::uint64_t>(std::ceil(stamp_s * ns_per_s));
        const auto &box = old.route.boxes[piece];
        if (contains(box, from) && contains(box, point) && map.checkRegion(box, query) == Verdict::Clear) {
            prefix.boxes.push_back(box);
            ++prefix.retained;
        } else {
            const auto repaired = map.inflateSeed(from, point, settings.search.expansion_m, query);
            if (!repaired) {
                break;
            }
            prefix.boxes.push_back(*repaired);
        }
        prefix.length_m += edge_m;
        prefix.points_m.push_back(point);
        prefix.durations_s.push_back(stamp_s - previous_s);
        previous_s = stamp_s;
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
    const auto &start_m = prefix.points_m.back();
    Query query{static_cast<std::uint64_t>(std::ceil(job.switch_s * ns_per_s)),
                static_cast<std::uint64_t>(settings.evidence_s * ns_per_s),
                settings.half_extent_m + settings.search_margin_m};
    auto route = tail(job, options, start_m, query, stages);
    if (!route && settings.search_margin_m > 0.0) {
        query.half_extent_m = settings.half_extent_m;
        route = tail(job, options, start_m, query, stages);
    }
    if (!route || prefix.boxes.empty()) {
        return route;
    }

    // 前缀末端与搜索首点共用一个结点。
    route->raw_m.insert(route->raw_m.begin(), prefix.points_m.begin(), prefix.points_m.end() - 1);
    route->guide_m.insert(route->guide_m.begin(), prefix.points_m.begin(), prefix.points_m.end() - 1);
    route->boxes.insert(route->boxes.begin(), prefix.boxes.begin(), prefix.boxes.end());
    return route;
}

}  // namespace motion_planner::navigation
