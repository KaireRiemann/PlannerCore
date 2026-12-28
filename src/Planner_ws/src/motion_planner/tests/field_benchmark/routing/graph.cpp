#include "routing/graph.hpp"
#include <algorithm>
#include <map>
#include <queue>
#include <set>

namespace forest {
namespace {
using Index = mapping::planning::GridIndex;

/** @brief 给世界格点提供确定性字典序。
 * @param left 左格点。
 * @param right 右格点。
 * @return 左格点在前时为真。
 */
bool earlier(const Index &left, const Index &right) {
    return std::lexicographical_compare(left.data(), left.data() + left.size(),
                                        right.data(), right.data() + right.size());
}
}

Roadmap::Roadmap(const nav::MapView &map, const nav::Query &body, const nav::Position &origin,
                 EdgeCache *cache) {
    const double spacing_m = map.resolutionM();
    const Index root = (origin / spacing_m).array().round().cast<int>();
    const nav::Position initial = root.cast<double>() * spacing_m;
    if (map.checkSegment(initial, initial, body) != nav::Verdict::Clear) {
        throw std::runtime_error("graph root not observed");
    }

    // 广度遍历只存可达格点，边检查通过前不创建新顶点。
    std::map<Index, std::size_t, decltype(&earlier)> ids(earlier);
    ids.emplace(root, 0);
    std::vector<Index> grid{root};
    points_m_.push_back(initial);
    constexpr int side = Neighborhood::side;
    constexpr int stencil = Neighborhood::stencil;
    if (cache) {
        cache->begin(map, body);
    }
    for (std::size_t vertex = 0; vertex < grid.size(); ++vertex) {
        edges_.emplace_back();
        auto *star = cache ? &cache->visit(map, body, grid[vertex]) : nullptr;
        for (int code = 0; code < stencil; ++code) {
            const Index offset(code % side - 1, code / side % side - 1, code / (side * side) - 1);
            const Index next = grid[vertex] + offset;
            const auto found = ids.find(next);
            if (found != ids.end() && found->second <= vertex) {
                continue;
            }
            const nav::Position target = next.cast<double>() * spacing_m;
            const bool known = star && star->tested.test(code);
            const bool clear = known ? star->clear.test(code)
                                     : map.checkSegment(points_m_[vertex], target, body) == nav::Verdict::Clear;
            if (star) {
                ++cache->checks;
                cache->hits += known;
                star->tested.set(code);
                star->clear.set(code, clear);
            }
            if (!clear) {
                continue;
            }

            const auto entry = ids.emplace(next, grid.size());
            if (entry.second) {
                grid.push_back(next);
                points_m_.push_back(target);
            }
            edges_[vertex].push_back(entry.first->second);
        }
    }

    // 静态对称扫掠只测一次，反向邻接写回已处理过的行。
    for (std::size_t vertex = 0; vertex < edges_.size(); ++vertex) {
        for (auto next : edges_[vertex]) {
            if (next > vertex) {
                edges_[next].push_back(vertex);
            }
        }
    }
}

std::vector<Mission> Roadmap::missions() const {
    constexpr int bearings = 12;
    const double horizon_m = nav::SearchOptions{}.horizon_m;
    constexpr double sensor_range_m = 12;
    const auto &center = points_m_.front();
    std::vector<Mission> result;
    std::set<std::pair<std::size_t, std::size_t>> used;
    for (int bearing = 0; bearing < bearings; ++bearing) {
        // 在相反方向的两个量程端点附近各取最近的可达点，避免按求解成功率筛选任务。
        const double angle = std::acos(-1.0) * bearing / bearings;
        const nav::Position ray(std::cos(angle), std::sin(angle), 0);
        const auto nearest = [&](const nav::Position &target) {
            auto distance = [&](const auto &point) {
                return (point - target).squaredNorm();
            };
            auto iterator = std::min_element(points_m_.begin(), points_m_.end(),
                [&](const auto &left, const auto &right) { return distance(left) < distance(right); });
            return static_cast<std::size_t>(iterator - points_m_.begin());
        };
        const auto start = nearest(center - sensor_range_m * ray);
        const auto goal = nearest(center + sensor_range_m * ray);
        const auto key = std::minmax(start, goal);
        if ((points_m_[start] - points_m_[goal]).norm() > horizon_m && used.insert(key).second) {
            result.push_back({start, goal});
        }
    }
    return result;
}

std::vector<std::size_t> Roadmap::shortest(Mission mission, const std::vector<double> &bias) const {
    using Entry = std::pair<double, std::size_t>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
    std::vector<double> distance(points_m_.size(), std::numeric_limits<double>::infinity());
    std::vector<std::optional<std::size_t>> parent(points_m_.size());
    distance[mission.start] = 0;
    queue.emplace(0, mission.start);

    // 对称非负边代价，弹出真实目标才结束，禁止以接力点冒充终点。
    while (!queue.empty()) {
        const auto [cost, vertex] = queue.top();
        queue.pop();
        if (cost != distance[vertex]) {
            continue;
        }
        if (vertex == mission.goal) {
            break;
        }
        for (const auto next : edges_[vertex]) {
            const double length_m = (points_m_[vertex] - points_m_[next]).norm();
            const double trial = cost + length_m * (1 + (bias[vertex] + bias[next]) / 2);
            if (trial < distance[next]) {
                distance[next] = trial;
                parent[next] = vertex;
                queue.emplace(trial, next);
            }
        }
    }

    std::vector<std::size_t> route;
    for (std::optional<std::size_t> vertex = mission.goal; vertex; vertex = parent[*vertex]) {
        route.push_back(*vertex);
    }
    if (route.back() != mission.start) {
        throw std::logic_error("disconnected mission");
    }
    std::reverse(route.begin(), route.end());
    return route;
}

std::vector<nav::Path> Roadmap::seeds(const nav::MapView &map, const nav::Query &body,
                                      Mission mission, int count) const {
    if (!mission.isValid(points_m_.size()) || count < 1) {
        throw std::invalid_argument("invalid mission");
    }
    std::vector<double> bias(points_m_.size());
    std::vector<nav::Path> paths;
    for (int attempt = 0; attempt < count; ++attempt) {
        nav::Path raw;
        const auto indices = shortest(mission, bias);
        for (auto vertex : indices) {
            raw.push_back(points_m_[vertex]);
        }
        const auto path = simplify(map, body, raw);
        if (path.empty()) {
            throw std::logic_error("unverified roadmap edge");
        }
        if (std::find(paths.begin(), paths.end(), path) == paths.end()) {
            paths.push_back(path);
        }

        // 只惩罚既有路径及其一环邻居，狭窄必经边仍可复用。
        if (attempt + 1 < count) {
            for (auto vertex : indices) {
                bias[vertex] += 1;
                for (auto next : edges_[vertex]) {
                    bias[next] += 1.0 / edges_[vertex].size();
                }
            }
        }
    }
    return paths;
}

std::vector<nav::Path> Roadmap::reconnect(const nav::MapView &map, const nav::Query &body,
                                          const nav::Position &start_m, const nav::Position &goal_m,
                                          int count) const {
    const auto goal = std::find(points_m_.begin(), points_m_.end(), goal_m);
    if (goal == points_m_.end() || map.checkSegment(start_m, start_m, body) != nav::Verdict::Clear) {
        return {};
    }

    // 仅搜索一格体对角线以内的可见接入点。拒绝跨越遮挡吸附起点。
    double limit_m = std::sqrt(double(start_m.size())) * map.resolutionM();
    std::optional<Mission> mission;
    const auto end = static_cast<std::size_t>(goal - points_m_.begin());
    for (std::size_t vertex = 0; vertex < size(); ++vertex) {
        const double distance_m = (points_m_[vertex] - start_m).norm();
        if (vertex == end || distance_m > limit_m) {
            continue;
        }
        if (map.checkSegment(start_m, points_m_[vertex], body) == nav::Verdict::Clear) {
            mission = Mission{vertex, end};
            limit_m = distance_m;
        }
    }
    if (!mission) {
        return {};
    }

    // 将实际起点加入折线后再做直连和去重，禁止把格点当成交接位置。
    std::vector<nav::Path> paths;
    for (auto &path : seeds(map, body, *mission, count)) {
        if (start_m != path.front()) {
            path.insert(path.begin(), start_m);
        }
        auto guide = simplify(map, body, path);
        if (!guide.empty() && std::find(paths.begin(), paths.end(), guide) == paths.end()) {
            paths.push_back(std::move(guide));
        }
    }
    return paths;
}
}
