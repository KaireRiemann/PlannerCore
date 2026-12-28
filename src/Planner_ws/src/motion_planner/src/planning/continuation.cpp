#include "planning/continuation.hpp"
#include <algorithm>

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
    if (job.refine_final || !job.previous || job.previous->generation != job.generation || job.previous->braking) {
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
            prefix.retained_indices.push_back(prefix.regions.size() - 1);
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

namespace {
/** @brief 在给定复用端点之后搜索新增引导，额外搜索净空可以退回真实包络。
 * @param job 冻结的世界系目标与地图。
 * @param settings 在线动态和几何约束。
 * @param prefix 已检验的带时前缀。
 * @param until_s 搜索所需的证据覆盖时刻，ROS 秒。
 * @param[in,out] stages 统计搜索和凸域构建毫秒。
 * @return 完整连接后的引导，失败为空。
 */
std::optional<Route> assemble(const Request &job, const Settings &settings,
                            const Prefix &prefix, double until_s, Stages &stages) {
    if (!prefix.isValid()) {
        return std::nullopt;
    }
    auto options = settings.search;
    options.horizon_m -= prefix.length_m;
    const auto &incoming = job.head.col(Speed);
    if (prefix.exit_velocity_m_s.norm() > settings.tolerance_m_s) {
        options.forward = prefix.exit_velocity_m_s.normalized();
    } else if (incoming.norm() > settings.tolerance_m_s) {
        options.forward = incoming.normalized();
    }
    const auto &start_m = prefix.points_m.back();

    Query query{static_cast<std::uint64_t>(std::ceil(until_s * ns_per_s)),
                static_cast<std::uint64_t>(settings.evidence_s * ns_per_s),
                settings.half_extent_m + settings.search_margin_m};
    // 真实目标落在局部预算内时，额外余量不足不能把一个可达终点变成反复逼近的中继点。
    const auto &map = *job.sample->view;
    const bool in_range = (job.goal_m - start_m).norm() <= options.horizon_m;
    const bool tight_goal = in_range && map.checkSegment(job.goal_m, job.goal_m, query) != Verdict::Clear;
    if (tight_goal) {
        query.half_extent_m = settings.half_extent_m;
    }
    auto route = tail(job, options, start_m, query, settings.half_extent_m, stages);
    if (query.half_extent_m > settings.half_extent_m && !route) {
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

/** @brief 对同一时刻的多条局部路径计算等效绕行代价。用剩余距离比较不同终点。
 * @param route 待选引导及凸域。
 * @param job 固定目标和速度边界。
 * @param settings 巡航速度与加速度限制。
 * @return 等效距离（米），包括急转和未充分利用视距的惩罚。
 */
double detour(const Route &route, const Request &job, const Settings &settings) {
    const auto &path = route.guide_m;
    double length_m = 0;
    double turns_m = 0;
    Position previous = job.head.col(Speed);
    const double turning_m = settings.cruise_m_s * settings.cruise_m_s / settings.max_acceleration_m_s2;
    for (std::size_t index = 1; index < path.size(); ++index) {
        const Position chord = path[index] - path[index - 1];
        const double span_m = chord.norm();
        length_m += span_m;

        // 首边按当前动能计入反向起步，短边只按有效弦长计转角。
        const double cosine = std::clamp(previous.normalized().dot(chord.normalized()), -1.0, 1.0);
        const double scale_m = index == 1 ? previous.squaredNorm() / settings.max_acceleration_m_s2 :
            std::min({turning_m, previous.norm(), span_m});
        turns_m += scale_m * (1 - cosine);
        previous = chord;
    }
    const double remaining_m = (job.goal_m - path.back()).norm();
    const double progress_m = (job.goal_m - path.front()).norm() - remaining_m;
    const double usable_m = std::min(settings.search.horizon_m, (job.goal_m - path.front()).norm());
    const double unused_m = route.final ? 0.0 : std::max(0.0, usable_m - length_m);
    constexpr double unfilled_weight = 0.5;
    return length_m - progress_m + turns_m + unfilled_weight * unused_m;
}

/** @brief 剪枝后仅保留位置和时序未改变的连续前缀，重新确定进入后缀的真实导数。
 * @param[in,out] prefix 旧轨带时引导，按首个变化点截断。
 * @param route 缩短后的世界系引导。
 * @param job 父轨与未来接续秒。
 */
void alignPrefix(Prefix &prefix, const Route &route, const Request &job) {
    std::size_t kept = 0;
    double end_s = job.switch_s;
    prefix.length_m = 0;
    // 仅保留完全没有移动的结点，最后一段始终交给新增引导分时。
    while (kept < prefix.regions.size() && kept + 1 < route.regions.size() &&
           prefix.points_m[kept + 1] == route.guide_m[kept + 1]) {
        prefix.length_m += (prefix.points_m[kept + 1] - prefix.points_m[kept]).norm();
        end_s += prefix.durations_s[kept];
        ++kept;
    }
    prefix.regions.resize(kept);
    prefix.points_m.resize(kept + 1);
    prefix.durations_s.resize(kept);
    auto &retained = prefix.retained_indices;
    retained.erase(std::lower_bound(retained.begin(), retained.end(), kept), retained.end());
    prefix.exit_velocity_m_s.setZero();
    if (kept && job.previous) {
        prefix.exit_velocity_m_s = job.previous->evaluate(end_s).col(Speed);
    }
}
}  // namespace

std::optional<Route> extend(const Request &job, const Settings &settings,
                            Prefix &prefix, Stages &stages) {
    // 回程时旧自由格在切换点仍可能有效，却会在远端使用前过期。
    // 搜索预留巡航与加减速时间，最终仍按各段实际结束时间检查。
    const double ramp_s = settings.cruise_m_s / settings.max_acceleration_m_s2;
    const double travel_s = settings.search.horizon_m / settings.cruise_m_s + ramp_s;
    const double evidence_budget_s = settings.evidence_s - settings.timeout_s - settings.lead_s;
    const double until_s = job.switch_s + std::min(evidence_budget_s, travel_s);
    auto route = assemble(job, settings, prefix, until_s, stages);
    if (!route) {
        return std::nullopt;
    }

    // 在拼接后的整条路径上检测回绕。保留超半数剩余时间给后端与安全复核。
    const auto &map = *job.sample->view;
    const double excess_m = detour(*route, job, settings);
    const double trigger_m = settings.search.edge_m;
    const double to_goal_m = (job.goal_m - job.head.col(Location)).norm();
    const bool local = to_goal_m <= settings.search.horizon_m;
    const bool misses_goal = local && !route->final && !prefix.regions.empty();
    const bool winding = excess_m > trigger_m && (!prefix.regions.empty() || local);
    if ((misses_goal || winding) && Clock::now() < job.deadline) {
        Request fresh = job;
        const auto now = Clock::now();
        fresh.deadline = now + (job.deadline - now) / 2;
        Prefix direct;
        direct.points_m.push_back(job.head.col(Location));
        // 终点附近允许在真实包络内搜索另一条通道，后端仍保留原软净空。
        auto comparison = settings;
        if (local) {
            comparison.search_margin_m = 0;
        }
        auto alternative = assemble(fresh, comparison, direct, until_s, stages);
        ++stages.comparisons;

        // 接通终点最多获得一个栅格的优先量，不能为连通而接受远超旧轨的回绕。
        const bool completes = alternative && alternative->final && !route->final;
        const double threshold_m = completes ? excess_m + map.resolutionM() : excess_m - map.resolutionM();
        if (alternative && detour(*alternative, job, settings) < threshold_m) {
            route = std::move(alternative);
            prefix = std::move(direct);
            ++stages.reroutes;
        }
    }

    // 跨越旧轨与新段接缝剪掉重复凸域，避免每次延伸后不断累积短段。
    const auto begin = Clock::now();
    const auto before = route->regions.size();
    constexpr double overlap_fraction = 0.25;
    const double overlap_m = map.resolutionM() * overlap_fraction;
    shortcutCorridors(*route, overlap_m, settings.search.edge_m);
    stages.pruned += static_cast<int>(before - route->regions.size());
    alignPrefix(prefix, *route, job);
    stages.corridor_ms += elapsedMs(begin);
    return route;
}

}  // namespace motion_planner::navigation
