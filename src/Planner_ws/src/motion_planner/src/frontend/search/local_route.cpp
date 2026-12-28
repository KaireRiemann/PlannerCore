#include "frontend/search/local_route.hpp"
#include <algorithm>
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
    bool closed = false;

    /** @brief 校验世界位置及累计弧长。
     * @return 输入量有限且弧长非负时为真。
     */
    bool isValid() const {
        return point_m.allFinite() && std::isfinite(cost_m) && cost_m >= 0;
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

    /** @brief 优先处理估计总代价较小的节点。
     * @param other 同一队列中的候选。
     * @return 当前点优先级较低时为真。
     */
    bool operator<(const QueueItem &other) const {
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
    const double heuristic_gain = 1.35;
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
        if (Clock::now() >= deadline) {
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
        if (route.expanded - last_progress > plateau_budget && from.cost_m > options.edge_m &&
            visits.at(best).cost_m >= options.edge_m && partial_only) {
            break;
        }
        if (!partial_only && remaining_m <= options.edge_m && from.cost_m + remaining_m <= options.horizon_m &&
            connects(map, query, from.point_m, goal)) {
            best = current;
            route.final = true;
            break;
        }
        if (from.cost_m >= options.horizon_m - spacing) {
            // 离目标较近时继续寻找可绕过障碍的完整路线。
            if (partial_only && closest_m < distance_m - spacing) {
                break;
            }
            continue;
        }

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
            const double cost_m = from.cost_m + (point - from.point_m).norm();
            if (cost_m > options.horizon_m || (found != visits.end() && found->second.cost_m <= cost_m) ||
                !connects(map, query, from.point_m, point)) {
                continue;
            }
            const Vertex candidate{point, current, cost_m};
            if (!candidate.isValid()) {
                continue;
            }
            visits.insert_or_assign(next, candidate);
            // 仅改变队列顺序，路程预算仍使用物理弧长。首段优先沿当前速度推进。
            const double alignment = options.forward.dot(point - start);
            const double deviation_m = std::max(0.0, (point - start).norm() - alignment);
            const double bias_m = options.forward.isZero() ? 0.0 : deviation_m * options.edge_m /
                std::max(options.edge_m, cost_m);
            pending.push({next, cost_m + bias_m + heuristic_gain * (goal - point).norm()});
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

}  // namespace

/** @brief 按整段机体视线剪枝，再按最大边长分段构造共享交点的凸域。
 * @param map 冻结局部地图。
 * @param query 机体及证据约束。
 * @param options 边长限制和扩张量。
 * @param[in,out] route 将已证实路径简化并绑定走廊。
 * @param body_m 物理机体半边长（米），不重复扣除搜索的重叠余量。
 * @return 每条引导边均得到完整凸域时为真。
 */
bool buildCorridor(const MapView &map, const Query &query, const SearchOptions &options, Route &route,
                   double body_m) {
    if (!options.isValid() || route.raw_m.size() < 2 || !(body_m >= 0 && body_m <= query.half_extent_m)) {
        return false;
    }
    // 简化时仍留搜索净空，扩张时只扣真实机体。两相邻凸域各自保留种子周围的公共球。
    auto physical = query;
    physical.half_extent_m = body_m;
    route.guide_m.clear();
    route.regions.clear();
    route.guide_m.push_back(route.raw_m.front());
    std::size_t first = 0;
    while (first + 1 < route.raw_m.size()) {
        const Position start = route.raw_m[first];

        // 整个视距内先找可扫掠的最远点，再均分为 CIRI 种子。种子长度不限制视距。
        std::size_t last = route.raw_m.size() - 1;
        while (last > first && !connects(map, query, start, route.raw_m[last])) {
            --last;
        }
        const Position delta = route.raw_m[last] - start;
        const int count = static_cast<int>(std::ceil(delta.norm() / options.edge_m));
        if (count <= 0) {
            return false;
        }
        for (int index = 1; index <= count; ++index) {
            const double fraction = static_cast<double>(index) / count;
            const Position end = index == count ? route.raw_m[last] : Position(start + delta * fraction);
            const auto region = map.inflatePolytope(route.guide_m.back(), end, options.expansion_m,
                                                    physical, options.ciri_iterations);
            if (!region) {
                return false;
            }
            route.regions.push_back(*region);
            route.guide_m.push_back(end);
        }
        first = last;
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
            } else {
                route.expanded += repair.expanded;
            }
        }
        if (route.raw_m.empty()) {
            return std::nullopt;
        }
    }
    return SearchPath{std::move(route.raw_m), route.expanded, route.final};
}

}  // namespace motion_planner::navigation
