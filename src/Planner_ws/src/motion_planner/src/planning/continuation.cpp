#include "frontend/channel/diversity.hpp"
#include "planning/continuation.hpp"
#include <algorithm>

namespace motion_planner::navigation {
namespace {

/** @brief 搜索后提取最短可见弦，尚不支付 CIRI 的开销。
 * @param job 本轮冻结输入。
 * @param options 扣除已复用距离后的搜索限制。
 * @param start_m 已有引导末端，世界系米。
 * @param query 本次尝试的空间包络。
 * @param[in,out] stages 后台计时累计。
 * @return 仅包含新增引导，无进展或未证实时为空。
 */
std::optional<Route> tail(const Request &job, const SearchOptions &options, const Position &start_m,
                          const Query &query, Stages &stages) {
    const auto &map = *job.sample->view;
    const auto start = Clock::now();
    auto path = search(map, query, start_m, job.goal_m, options, job.deadline);
    stages.search_ms += elapsedMs(start);
    if (!path || !path->isValid() || options.cancelled() || Clock::now() >= job.deadline) {
        return std::nullopt;
    }

    // 先去除栅格锯齿，防止把同一通道的离散变体送入后端。
    const auto build = Clock::now();
    Route result;
    result.raw_m = std::move(path->points_m);
    result.expanded = path->expanded;
    result.final = path->final;
    const bool valid = simplify(map, query, options, result);
    stages.search_ms += elapsedMs(build);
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
        if (available_m < min_edge_m || settings.search.cancelled() || Clock::now() >= job.deadline) {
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
 * @param avoid_m 已知路线的世界系折线（米），仅供多样性搜索加权。
 * @param[in,out] stages 统计搜索和凸域构建毫秒。
 * @return 完整连接后的引导，失败为空。
 */
std::optional<Route> assemble(const Request &job, const Settings &settings,
                            const Prefix &prefix, double until_s, const std::vector<Path> &avoid_m,
                            Stages &stages) {
    if (!prefix.isValid()) {
        return std::nullopt;
    }
    auto options = settings.search;
    options.avoid_m = avoid_m;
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
    auto route = tail(job, options, start_m, query, stages);
    if (query.half_extent_m > settings.half_extent_m && !route) {
        query.half_extent_m = settings.half_extent_m;
        route = tail(job, options, start_m, query, stages);
    }
    if (!route || prefix.regions.empty()) {
        return route;
    }

    // 前缀末端与搜索首点共用一个结点。
    route->raw_m.insert(route->raw_m.begin(), prefix.points_m.begin(), prefix.points_m.end() - 1);
    route->guide_m.insert(route->guide_m.begin(), prefix.points_m.begin(), prefix.points_m.end() - 1);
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
 * @param guide_m 缩短后的世界系引导（米），最后一条边不继承时长。
 * @param job 父轨与未来接续秒。
 */
void alignPrefix(Prefix &prefix, const Path &guide_m, const Request &job) {
    std::size_t kept = 0;
    double end_s = job.switch_s;
    prefix.length_m = 0;
    // 仅保留完全没有移动的结点，最后一段始终交给新增引导分时。
    while (kept < prefix.regions.size() && kept + 2 < guide_m.size() &&
           prefix.points_m[kept + 1] == guide_m[kept + 1]) {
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

/** @brief 将搜索时域限定在旧自由证据仍可能覆盖的巡航加减速窗口。
 * @param job 接续时刻与冻结地图。
 * @param settings 速度、加速度和证据策略。
 * @return 世界系物理包络的预检查询，最终仍按实际段末秒数认证。
 */
Query lookahead(const Request &job, const Settings &settings) {
    const double ramp_s = settings.cruise_m_s / settings.max_acceleration_m_s2;
    const double travel_s = settings.search.horizon_m / settings.cruise_m_s + ramp_s;
    const double evidence_s = settings.evidence_s - settings.timeout_s - settings.lead_s;
    const double until_s = job.switch_s + std::min(evidence_s, travel_s);
    return {static_cast<std::uint64_t>(std::ceil(until_s * ns_per_s)),
            static_cast<std::uint64_t>(settings.evidence_s * ns_per_s), settings.half_extent_m};
}

/** @brief 用可见边接回历史通道。允许跳过失效中段，缺少安全连接时交给独立搜索。
 * @param job 冻结世界地图与未来 PVAJ。
 * @param settings 路程上限及种子边长（米）。
 * @param passage 同目标的历史分叉，旧证书不参与放行。
 * @return 由新位置出发的已验证折线，超时、过期、退化或预算不足时为空。
 */
std::optional<Route> reconnect(const Request &job, const Settings &settings, const Passage &passage) {
    const auto &path = passage.route.guide_m;
    const auto &map = *job.sample->view;
    const double lifetime_s = settings.search.horizon_m / settings.cruise_m_s;
    if (job.switch_s < passage.seen_s || job.switch_s - passage.seen_s > lifetime_s ||
        (job.previous && job.previous->channel_id == passage.id && !job.reuse_until_s)) {
        return std::nullopt;
    }

    // 由后向前找可见的汇合点，缩短已飞部分。剩余有序图用最短可见弦修复。
    const Position start = job.head.col(Location);
    const Query query = lookahead(job, settings);
    Route route;
    route.final = passage.route.final;
    route.raw_m.push_back(start);
    for (std::size_t next = path.size() - 1; next > 0; --next) {
        if (settings.search.cancelled() || Clock::now() >= job.deadline) {
            return std::nullopt;
        }
        const double distance_m = (path[next] - start).norm();
        if (distance_m >= map.resolutionM() && distance_m <= settings.search.horizon_m &&
            map.checkSegment(start, path[next], query) == Verdict::Clear) {
            route.raw_m.insert(route.raw_m.end(), path.begin() + next, path.end());
            break;
        }
    }
    if (!simplify(map, query, settings.search, route)) {
        // 一条历史分叉最多使用其剩余搜索时间份额，保留其他通道的搜索机会。
        const auto now = Clock::now();
        const auto cutoff = now + (job.deadline - now) / settings.channel_limit;
        if (!repairPassage(map, query, settings.search, cutoff, route)) {
            return std::nullopt;
        }
    }
    double length_m = 0;
    for (std::size_t edge = 1; edge < route.guide_m.size(); ++edge) {
        length_m += (route.guide_m[edge] - route.guide_m[edge - 1]).norm();
    }
    if (length_m > settings.search.horizon_m || (!route.final && length_m < settings.search.edge_m)) {
        return std::nullopt;
    }
    return route;
}

/** @brief 用横向阻断和接力点间距区分通道，同一路径保留更优引导。
 * @param[in,out] pool 本次请求独占的候选池。
 * @param branch 新引导及对应的时空前缀。
 * @param job 同一地图与切换点。
 * @param settings 相同物理约束与种子跨度。
 * @param[in,out] stages 比较计数及选择耗时。
 */
void insertBranch(std::vector<Branch> &pool, Branch branch, const Request &job,
                  const Settings &settings, Stages &stages) {
    const auto &map = *job.sample->view;
    const auto &path = branch.route.guide_m;
    const double progress_m = (job.head.col(Location) - job.goal_m).norm() - (path.back() - job.goal_m).norm();
    if (!branch.isValid() || (job.refine_final && !branch.route.final) ||
        (!branch.route.final && progress_m < std::min(map.resolutionM(), settings.tolerance_m))) {
        return;
    }

    // 相同终点的不同绕障方向独立保留，远端接力点也可以不同。
    for (auto &existing : pool) {
        ++stages.comparisons;
        const auto &other = existing.route.guide_m;
        const bool distinct_relay = (path.back() - other.back()).norm() > settings.search.edge_m;
        if (distinct_relay || separated(map, lookahead(job, settings), other, path)) {
            continue;
        }
        const bool completes = branch.route.final && !existing.route.final;
        const double bias_m = completes ? -map.resolutionM() : map.resolutionM();
        if (branch.detour_m + bias_m < existing.detour_m) {
            existing = std::move(branch);
            ++stages.reroutes;
        }
        return;
    }
    pool.push_back(std::move(branch));
}

}  // namespace

std::vector<Branch> branches(const Request &job, const Settings &settings,
                             const Prefix &prefix, Stages &stages) {
    std::vector<Branch> pool;
    const auto &map = *job.sample->view;
    const double until_s = lookahead(job, settings).until_ns / ns_per_s;
    Prefix direct;
    direct.points_m.push_back(job.head.col(Location));
    std::vector<Path> avoid_m;

    // 保留基础 A*。优先续飞，复用段有折角、未覆盖视距或受阻时从同一 PVAJ 独立搜索。
    const auto append = [&](const Prefix &seed, const Settings &policy) {
        auto route = assemble(job, policy, seed, until_s, avoid_m, stages);
        if (!route) {
            return;
        }
        const auto start = Clock::now();
        const double cost_m = detour(*route, job, settings);
        insertBranch(pool, {std::move(*route), seed, cost_m}, job, settings, stages);
        stages.selection_ms += elapsedMs(start);
    };
    append(prefix, settings);
    const auto needs_search = [&]() {
        return pool.empty() || pool.front().detour_m > map.resolutionM() ||
               pool.front().route.expanded > 0 || job.reuse_until_s.has_value();
    };
    // 稳定段每飞过约一条种子边再探索。风险和无路径立即重搜。
    const double refresh_s = settings.search.edge_m / settings.cruise_m_s;
    const bool periodic = !job.memory.explored_s || job.switch_s - *job.memory.explored_s >= refresh_s;
    const bool local = (job.goal_m - job.head.col(Location)).norm() <= settings.search.horizon_m;
    const bool misses_goal = local && !pool.empty() && !pool.front().route.final;
    const bool winding = !pool.empty() && pool.front().detour_m > settings.search.edge_m;
    const bool urgent = job.reuse_until_s || pool.empty() || prefix.regions.empty();
    const bool explore = urgent || (periodic && (misses_goal || winding || needs_search()));
    stages.explored = stages.explored || explore;
    // 在上一轮稀疏图上重连，先过滤被占据的边，只对缺口或尚未探索的分叉补搜。
    if (settings.channel_limit > 1 && (explore || pool.empty() || job.refine_final)) {
        const auto begin = Clock::now();
        for (const auto &passage : job.memory.paths) {
            if (settings.search.cancelled() || Clock::now() >= job.deadline || static_cast<int>(pool.size()) >= settings.channel_limit) {
                break;
            }
            auto route = reconnect(job, settings, passage);
            if (route && (pool.empty() || route->final || separated(map, lookahead(job, settings),
                    pool.front().route.guide_m, route->guide_m))) {
                const double cost_m = detour(*route, job, settings);
                insertBranch(pool, {std::move(*route), direct, cost_m, passage.id}, job, settings, stages);
                ++stages.reconnected;
            }
        }
        stages.search_ms += elapsedMs(begin);
    }
    if (!prefix.regions.empty() && explore && !settings.search.cancelled() && Clock::now() < job.deadline) {
        auto comparison = settings;
        if (local) {
            comparison.search_margin_m = 0;
        }
        append(direct, comparison);
    }

    // 在原走廊末端接不通或遇到风险时，从分叉前的最后一个旧结点补搜。
    // 被截掉的旧时长不参与新引导，未改变部分继续使用真实 PVAJ 和物理时长。
    const bool blocked_tail = pool.empty() || job.reuse_until_s || winding;
    if (explore && blocked_tail && prefix.regions.size() > 1 && !settings.search.cancelled() && Clock::now() < job.deadline) {
        Prefix shorter = prefix;
        alignPrefix(shorter, prefix.points_m, job);
        append(shorter, settings);
    }

    // 每条新路径只改变发现代价，按物理长度和方向重新评价。无额外余量时仍保留机体。
    if (pool.empty() && !settings.search.cancelled() && Clock::now() < job.deadline) {
        auto physical = settings;
        physical.search_margin_m = 0;
        append(direct, physical);
    }
    for (int attempt = 1; explore && attempt < settings.channel_limit && !pool.empty(); ++attempt) {
        if (!needs_search() || settings.search.cancelled() || Clock::now() >= job.deadline || static_cast<int>(pool.size()) >= settings.channel_limit) {
            break;
        }
        // 每轮叠加最近一条引导；重复命中同一路时逐步增加其探索惩罚。
        avoid_m.push_back(pool.back().route.guide_m);
        if (attempt == 1 && pool.size() > 1) {
            avoid_m.push_back(pool.front().route.guide_m);
        }
        append(direct, settings);
    }

    // 优先将易接续、低绕行的路线交给后端。代价接近时沿用先发现的旧轨引导。
    std::stable_sort(pool.begin(), pool.end(), [](const Branch &left, const Branch &right) {
        return left.detour_m < right.detour_m;
    });
    // 有竞争机会时为热启动保留一个名额，不能挤掉唯一的更优解。
    const auto warm = std::find_if(pool.begin(), pool.end(), [](const Branch &branch) {
        return !branch.prefix.regions.empty();
    });
    if (settings.solve_limit > 1 && warm != pool.end() && warm - pool.begin() >= settings.solve_limit) {
        std::iter_swap(warm, pool.begin() + settings.solve_limit - 1);
    }
    if (pool.size() > static_cast<std::size_t>(settings.channel_limit)) {
        pool.resize(settings.channel_limit);
    }
    stages.candidates += static_cast<int>(pool.size());
    return pool;
}

/** @brief 用凸性证明新弦完整落入历史凸域，远端新增段按新查询时刻重证。
 * @param from 世界系弦起点，米。
 * @param end 世界系弦终点，米。
 * @param cache 已按同一时域验证的本轮域。
 * @param job 包含上轮索引和当前地图的只读请求。
 * @param query 当前完整物理包络与预检时刻。
 * @param[in,out] stages 记录跨轮命中次数。
 * @return 满足包含与地图条件的凸域副本，无匹配时为空。
 */
std::optional<Polytope> reusableRegion(const Position &from, const Position &end,
                                       const std::vector<Route> &cache, const Request &job,
                                       const Query &query, Stages &stages) {
    for (const auto &route : cache) {
        for (const auto &region : route.regions) {
            if (region.contains(from) && region.contains(end)) {
                return region;
            }
        }
    }

    // 窄域恰好包含新弦也可能限制平滑，优先复用有至少四分之一格调整余量的域。
    const double margin_m = job.sample->view->resolutionM() / 4;
    for (const auto &path : job.memory.paths) {
        for (const auto &region : path.route.regions) {
            if (!region.contains(from) || !region.contains(end)) {
                continue;
            }
            const auto interior = [&](const Position &point) {
                if ((point - region.bounds.lower_m).minCoeff() < margin_m ||
                    (region.bounds.upper_m - point).minCoeff() < margin_m) {
                    return false;
                }
                return std::all_of(region.cuts.begin(), region.cuts.end(), [&](const auto &face) {
                    return face.normal.dot(point) + margin_m <= face.limit_m;
                });
            };
            if (interior(from) && interior(end) && job.sample->view->certifies(region, query)) {
                ++stages.historical_regions;
                return region;
            }
        }
    }
    return std::nullopt;
}

bool inflateBranch(const Request &job, const Settings &settings, Branch &branch,
                   std::vector<Route> &cache, Stages &stages) {
    if (!branch.isValid()) {
        return false;
    }
    auto &route = branch.route;
    route.regions = branch.prefix.regions;
    const auto &map = *job.sample->view;
    const auto query = lookahead(job, settings);

    // 同轮先用包含关系复用新弦。跨轮必须按新时域重新认证整个凸域。
    Route tail;
    tail.guide_m.push_back(branch.prefix.points_m.back());
    for (std::size_t edge = branch.prefix.regions.size(); edge + 1 < route.guide_m.size(); ++edge) {
        if (settings.search.cancelled() || Clock::now() >= job.deadline) {
            return false;
        }
        const auto &from = route.guide_m[edge];
        const auto &end = route.guide_m[edge + 1];
        const auto region = reusableRegion(from, end, cache, job, query, stages);
        if (region) {
            tail.regions.push_back(*region);
            ++stages.shared_regions;
        } else {
            auto region = map.inflatePolytope(from, end, settings.search.expansion_m, query,
                                              settings.search.ciri_iterations);
            if (!region) {
                return false;
            }
            tail.regions.push_back(std::move(*region));
        }
        tail.guide_m.push_back(end);
        route.regions.push_back(tail.regions.back());
    }
    tail.raw_m = tail.guide_m;
    cache.push_back(std::move(tail));

    // 非相邻凸域内缩后直连，重新确定可精确继承时长的最长前缀。
    const auto before = route.regions.size();
    constexpr double overlap_fraction = 0.25;
    shortcutCorridors(route, map.resolutionM() * overlap_fraction, settings.search.edge_m);
    stages.pruned += static_cast<int>(before - route.regions.size());
    alignPrefix(branch.prefix, route.guide_m, job);
    return route.isValid() && branch.prefix.isValid();
}

}  // namespace motion_planner::navigation
