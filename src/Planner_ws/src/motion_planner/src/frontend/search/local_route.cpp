#include "frontend/search/local_route.hpp"
#include "frontend/channel/diversity.hpp"
#include <algorithm>
#include <limits>
#include <queue>
#include <unordered_map>

namespace motion_planner::navigation {
namespace {
using mapping::planning::GridIndex;

/** 按值记录父索引，堆中的旧代价在出队时丢弃。 */
struct Vertex {
    Position point_m;
    std::optional<GridIndex> parent;
    double cost_m;
    double length_m = 0;
    bool closed = false;

    /** @brief 校验世界位置及累计弧长。
     * @return 输入量有限且弧长非负时为真。
     */
    bool isValid() const {
        return point_m.allFinite() && std::isfinite(cost_m) && cost_m >= length_m && length_m >= 0;
    }
};

struct Hash {
    /** @brief 哈希世界格号，不依赖滚动地图的物理槽位。
     * @param index 世界格号。
     * @return 三轴混合键。
     */
    std::size_t operator()(const GridIndex &index) const {
        constexpr std::size_t prime = 16777619;
        std::size_t hash = 0;
        for (int axis = 0; axis < index.size(); ++axis) {
            hash = hash * prime ^ std::hash<int>{}(index(axis));
        }
        return hash;
    }
};

struct QueueItem {
    GridIndex index;
    double estimate_m;
    double turn_m = 0.0;

    /** @brief 优先处理估计总代价较小的节点。
     * @param other 同一队列中的候选。
     * @return 当前点优先级较低时为真。
     */
    bool operator<(const QueueItem &other) const {
        if (estimate_m == other.estimate_m) {
            return turn_m > other.turn_m;
        }
        return estimate_m > other.estimate_m;
    }
};

using Visits = std::unordered_map<GridIndex, Vertex, Hash>;

/** @brief 对角边必须容纳整段的机体扫掠，不能通过角点穿越未证实格。
 * @param map 只读地图。
 * @param query 同一机体及最晚使用时刻。
 * @param start 世界起点（米）。
 * @param end 世界终点（米）。
 * @return 整条边安全时为真。
 */
bool connects(const MapView &map, const Query &query, const Position &start, const Position &end) {
    return map.checkSegment(start, end, query) == Verdict::Clear;
}

/** @brief 以三维 A* 搜索，无法直达时取本轮已验证的最接近目标节点。
 * @param map 当前冻结局部地图。
 * @param query 证据和机体查询。
 * @param start 世界系当前规划起点（米）。
 * @param goal 世界系最终目标（米）。
 * @param options 距离及展开预算。
 * @param deadline 单调时钟截止时刻。
 * @param[out] route 记录搜索节点数和未经简化的折线。
 * @return 找到真实终点或具有进展的局部接力点时为真。
 */
bool trace(const MapView &map, const Query &query, const Position &start, const Position &goal,
           const SearchOptions &options, Clock::time_point deadline, Route &route) {
    // 格点选在体素交界处，每条边按完整机体复核，首尾保留连续坐标。
    const double spacing = map.resolutionM() * options.coarse_stride;
    constexpr double frontier_gain = 1.35;
    const int plateau_budget = std::max(1, static_cast<int>(std::ceil(options.horizon_m / spacing)));
    int last_progress = 0;
    const GridIndex root = (start / spacing).array().round().cast<int>();
    const double distance_m = (start - goal).norm();
    Visits visits;
    visits.emplace(root, Vertex{start, std::nullopt, 0.0});
    std::priority_queue<QueueItem> pending;
    pending.push({root, distance_m});
    GridIndex best = root;
    double closest_m = distance_m;

    // 本次冻结证据下，终点包络本身未通过就不可能连通。按局部接力处理，
    // 仍允许下次新地图或真实机体查询重新判断，不能将这里的结果缓存为永久障碍。
    const bool partial_only = distance_m > options.horizon_m || !connects(map, query, goal, goal);

    // 每次只延伸已知空间，只有真实目标连接成功才允许结束任务。
    while (!pending.empty() && route.expanded < options.nodes) {
        if (options.cancelled() || Clock::now() >= deadline) {
            break;
        }
        const GridIndex current = pending.top().index;
        pending.pop();
        auto &from = visits.at(current);
        if (from.closed) {
            continue;
        }
        from.closed = true;
        ++route.expanded;
        const double remaining_m = (from.point_m - goal).norm();
        if (remaining_m < closest_m) {
            best = current;
            closest_m = remaining_m;
            last_progress = route.expanded;
        }

        // 前方观测边界无法继续延伸时，保留已有足够长度的接力路径。
        if (route.expanded - last_progress > plateau_budget && from.length_m > options.edge_m &&
            visits.at(best).length_m >= options.edge_m && partial_only) {
            break;
        }
        if (!partial_only && remaining_m <= options.edge_m && from.length_m + remaining_m <= options.horizon_m &&
            connects(map, query, from.point_m, goal)) {
            best = current;
            route.final = true;
            break;
        }
        if (partial_only && from.length_m >= options.horizon_m - spacing) {
            // 只有接力搜索才在视距前沿早停。可连接真实目标时保留全部预算内的邻边。
            if (closest_m < distance_m - spacing) {
                break;
            }
            continue;
        }

        // 只给额外分支按离开当前格的距离加权，物理窗口与接力点仍按米计算。
        const double radius_m = std::max(spacing, options.edge_m / 2);
        const double weight = overlapWeight(from.point_m, options.avoid_m, radius_m);

        // 三进制枚举 26 邻域。松弛成功后才入堆，避免重复几何查询。
        constexpr int side = 3;
        constexpr int count = side * side * side;
        for (int code = 0; code < count; ++code) {
            const GridIndex offset{code % side - 1, code / side % side - 1, code / (side * side) - 1};
            const GridIndex next = current + offset;
            const auto found = visits.find(next);
            if (found != visits.end() && found->second.closed) {
                continue;
            }
            const Position point = next.cast<double>() * spacing;
            const double step_m = (point - from.point_m).norm();
            const double length_m = from.length_m + step_m;
            const double cost_m = from.cost_m + (1 + weight) * step_m;
            if (length_m > options.horizon_m || (found != visits.end() && found->second.cost_m <= cost_m) ||
                !connects(map, query, from.point_m, point)) {
                continue;
            }
            const Vertex candidate{point, current, cost_m, length_m};
            if (!candidate.isValid()) {
                continue;
            }
            visits.insert_or_assign(next, candidate);
            // 仅改变队列顺序，路程预算仍使用物理弧长。首段优先沿当前速度推进。
            const double alignment = options.forward.dot(point - start);
            const double deviation_m = std::max(0.0, (point - start).norm() - alignment);
            const double bias_m = options.forward.isZero() ? 0.0 : deviation_m * options.edge_m /
                std::max(options.edge_m, length_m);
            // 基础搜索以欧氏距离作为一致启发，方向仅打破平局。弹出并直连时，
            // 总路长恰好达到优先队列下界。远端接力仍限时优先向观测前沿推进。
            const double distance_left_m = (goal - point).norm();
            const double estimate_m = partial_only ? cost_m + bias_m + frontier_gain * distance_left_m :
                                                     cost_m + distance_left_m;
            pending.push({next, estimate_m, bias_m});
        }
    }

    // 不把重复在原地求解当成进展。精确到格点的目标只保留一次。
    constexpr double coincidence_m = 1e-7;
    if (!route.final && best == root) {
        return false;
    }
    if (route.final && (goal - visits.at(best).point_m).norm() > coincidence_m) {
        route.raw_m.push_back(goal);
    }
    for (std::optional<GridIndex> index = best; index; index = visits.at(*index).parent) {
        route.raw_m.push_back(visits.at(*index).point_m);
    }
    std::reverse(route.raw_m.begin(), route.raw_m.end());
    return route.raw_m.size() >= 2;
}

/** @brief 将前沿搜索选定的接力点固定，使用余下预算按一致启发重新求最短栅格路。
 * @param map 同一只读快照。
 * @param query 不放宽原搜索证据和机体边界。
 * @param options 选中路径的栅格步长和整次搜索展开预算。
 * @param deadline 整次搜索的单调截止时刻。
 * @param[in,out] route 保留接力点与非终段语义，精修失败不覆盖已找到的路径。
 */
void refineRelay(const MapView &map, const Query &query, SearchOptions options,
                 Clock::time_point deadline, Route &route) {
    const auto now = Clock::now();
    if (route.final || route.expanded >= options.nodes || now >= deadline) {
        return;
    }
    const auto &start_m = route.raw_m.front();
    const auto &relay_m = route.raw_m.back();
    if (connects(map, query, start_m, relay_m)) {
        // 直连已达欧氏下界，后续可见图会直接取弦。
        return;
    }

    // 额外搜索至多消耗剩余墙钟预算的四分之一。没有取出完整目标时保持原路径。
    constexpr int budget_divisor = 4;
    const auto cutoff = now + (deadline - now) / budget_divisor;
    options.nodes -= route.expanded;
    Route candidate;
    const bool found = trace(map, query, start_m, relay_m, options, cutoff, candidate);
    route.expanded += candidate.expanded;
    if (found && candidate.final && candidate.raw_m.back() == relay_m) {
        route.raw_m = std::move(candidate.raw_m);
    }
}

/** @brief 在原始折点有向无环图上求最短可见折线，避免贪心跨到不利折点。
 * @param map 搜索时使用的同一只读地图。
 * @param query 统一机体包络与证据时刻。
 * @param path 世界系米制原始折点，至少两点。
 * @return 每个可行节点通向终点的下一下标，起点不可达时为空。
 */
std::optional<std::vector<std::size_t>> shortestVisible(const MapView &map, const Query &query,
                                                        const Path &path) {
    const std::size_t last = path.size() - 1;
    std::vector<std::size_t> next(path.size(), last);
    if (connects(map, query, path.front(), path.back())) {
        return next;
    }

    // 由后向前求解，已知后缀最小弧长作为精确下界。等长时保留更远的可见节点。
    std::vector<double> costs_m(path.size(), std::numeric_limits<double>::infinity());
    costs_m.back() = 0;
    for (std::size_t end = last; end > 0; --end) {
        const std::size_t first = end - 1;
        for (std::size_t to = last; to > first; --to) {
            const double cost_m = (path[to] - path[first]).norm() + costs_m[to];
            if (cost_m >= costs_m[first] || !connects(map, query, path[first], path[to])) {
                continue;
            }
            next[first] = to;
            costs_m[first] = cost_m;
            if (to == last) {
                break;
            }
        }
    }
    if (!std::isfinite(costs_m.front())) {
        return std::nullopt;
    }
    return next;
}

}  // namespace

bool simplify(const MapView &map, const Query &query, const SearchOptions &options, Route &route) {
    if (!options.isValid() || route.raw_m.size() < 2) {
        return false;
    }
    route.guide_m.clear();
    route.regions.clear();
    const auto successors = shortestVisible(map, query, route.raw_m);
    if (!successors) {
        return false;
    }

    // 只对最终选中的边做等长分段，CIRI 种子长度与视线范围相互独立。
    route.guide_m.push_back(route.raw_m.front());
    std::size_t first = 0;
    while (first + 1 < route.raw_m.size()) {
        const Position start = route.raw_m[first];
        const std::size_t last = successors->at(first);
        const Position delta = route.raw_m[last] - start;
        const int count = static_cast<int>(std::ceil(delta.norm() / options.edge_m));
        if (count <= 0) {
            return false;
        }
        for (int index = 1; index <= count; ++index) {
            const double fraction = static_cast<double>(index) / count;
            const Position end = index == count ? route.raw_m[last] : Position(start + delta * fraction);
            route.guide_m.push_back(end);
        }
        first = last;
    }
    return true;
}

bool buildCorridor(const MapView &map, const Query &query, const SearchOptions &options, Route &route,
                   double body_m) {
    if (!(body_m >= 0 && body_m <= query.half_extent_m) || !simplify(map, query, options, route)) {
        return false;
    }

    // 搜索额外余量只决定引导，实际膨胀只扣一次物理包络。
    auto physical = query;
    physical.half_extent_m = body_m;
    for (std::size_t edge = 1; edge < route.guide_m.size(); ++edge) {
        const auto region = map.inflatePolytope(route.guide_m[edge - 1], route.guide_m[edge],
                                                options.expansion_m, physical, options.ciri_iterations);
        if (!region) {
            return false;
        }
        route.regions.push_back(*region);
    }
    return route.isValid();
}

std::optional<SearchPath> search(const MapView &map, const Query &query, const Position &start_m,
                            const Position &goal_m, const SearchOptions &options, Clock::time_point deadline) {
    if (!options.isValid() || !goal_m.allFinite() || !map.locate(start_m) || Clock::now() >= deadline ||
        options.horizon_m / options.edge_m > options.nodes ||
        !connects(map, query, start_m, start_m)) {
        return std::nullopt;
    }

    // 远点优先试局部直达，超过窗口的目标始终保留在上层任务中。
    const Position delta = goal_m - start_m;
    const double distance_m = delta.norm();
    if (!(distance_m > 0.0 && std::isfinite(distance_m))) {
        return std::nullopt;
    }
    Route route;
    const double length_m = std::min(distance_m, options.horizon_m);
    const Position local = distance_m <= options.horizon_m ? goal_m : start_m + delta * (length_m / distance_m);
    if (connects(map, query, start_m, local)) {
        route.final = distance_m <= options.horizon_m;
        const int edges = static_cast<int>(std::ceil(length_m / options.edge_m));
        route.raw_m.push_back(start_m);
        for (int edge = 1; edge < edges; ++edge) {
            route.raw_m.push_back(start_m + (local - start_m) * (double(edge) / edges));
        }
        route.raw_m.push_back(local);
    } else {
        // 粗层仍按原分辨率扫掠。窄门、短后缀或没有足够进展时退回细层。
        auto coarse = options;
        if (std::sqrt(3.0) * map.resolutionM() * coarse.coarse_stride > options.edge_m) {
            coarse.coarse_stride = 1;
        }
        const bool found = trace(map, query, start_m, goal_m, coarse, deadline, route);
        const bool short_path = !found || (route.raw_m.back() - start_m).norm() < options.edge_m;
        if (coarse.coarse_stride > 1 && !route.final && short_path && route.expanded < options.nodes) {
            auto fine = options;
            fine.coarse_stride = 1;
            fine.nodes -= route.expanded;
            Route repair;
            if (trace(map, query, start_m, goal_m, fine, deadline, repair) &&
                (!found || (repair.raw_m.back() - goal_m).norm() < (route.raw_m.back() - goal_m).norm())) {
                repair.expanded += route.expanded;
                route = std::move(repair);
                coarse.coarse_stride = fine.coarse_stride;
            } else {
                route.expanded += repair.expanded;
            }
        }
        if (route.raw_m.empty()) {
            return std::nullopt;
        }
        refineRelay(map, query, coarse, deadline, route);
    }
    return SearchPath{std::move(route.raw_m), route.expanded, route.final};
}

}  // namespace motion_planner::navigation
