#include "frontend/guide.hpp"
#include "planning/flight.hpp"

namespace forest {
nav::Path simplify(const nav::MapView &map, const nav::Query &query, const nav::Path &raw_m) {
    if (raw_m.size() < 2) {
        return {};
    }
    nav::Path points_m{raw_m.front()};
    const double limit_m = nav::SearchOptions{}.edge_m;
    std::size_t first = 0;
    while (first + 1 < raw_m.size()) {
        // 从远端反向寻找可达弦。保留原搜索的相邻长直边，仍独立验证其扫掠体。
        std::size_t last = raw_m.size() - 1;
        while (last > first) {
            const bool eligible = last == first + 1 || (raw_m[first] - raw_m[last]).norm() <= limit_m;
            if (eligible && map.checkSegment(raw_m[first], raw_m[last], query) == nav::Verdict::Clear) {
                break;
            }
            --last;
        }
        if (last == first) {
            return {};
        }
        points_m.push_back(raw_m[last]);
        first = last;
    }
    return points_m;
}

std::optional<Guide> searchGuide(const nav::MapView &map, const nav::Query &body,
                                 const nav::Position &origin, const nav::Position &goal) {
    // 搜索失败才回退，任何下游场或凸域构造结果都不能改变公共输入。
    for (bool fallback : {false, true}) {
        auto query = body;
        if (!fallback) {
            query.half_extent_m += nav::Settings{}.search_margin_m;
        }
        const auto path = nav::search(map, query, origin, goal, {}, nav::Clock::time_point::max());
        if (!path) {
            continue;
        }
        Guide guide{path->points_m, simplify(map, query, path->points_m), fallback, path->final};
        if (guide.isValid()) {
            return guide;
        }
    }
    return std::nullopt;
}

nav::Box workspace(const nav::MapView &map, const nav::Query &body) {
    const auto inset = nav::Position::Constant(body.half_extent_m);
    const auto bounds = map.bounds();
    return {bounds.lower_m + inset, bounds.upper_m - inset};
}
}
