#include "frontend/channel/diversity.hpp"
#include <algorithm>

namespace motion_planner::navigation {

bool repairPassage(const MapView &map, const Query &query, const SearchOptions &options,
                   Clock::time_point deadline, Route &route) {
    const auto &path = route.raw_m;
    if (path.size() < 2 || Clock::now() >= deadline || !options.isValid()) {
        return false;
    }
    const auto clear = [&](std::size_t edge) {
        return map.checkSegment(path[edge], path[edge + 1], query) == Verdict::Clear;
    };

    // 锁定连续可见的公共前后缀，按真实弦长扣减窗口。没有复用价值时交回全局部搜索。
    std::size_t first = 0;
    std::size_t last = path.size() - 1;
    double shared_m = 0;
    while (first < last && clear(first)) {
        shared_m += (path[first + 1] - path[first]).norm();
        ++first;
    }
    while (first < last && clear(last - 1)) {
        shared_m += (path[last] - path[last - 1]).norm();
        --last;
    }
    if (last == path.size() - 1 || first == last || shared_m >= options.horizon_m) {
        return false;
    }

    // 仅修复分离点与汇合点之间的缺口，不允许把部分搜索的前沿误认为已接通。
    auto local = options;
    local.horizon_m -= shared_m;
    local.edge_m = std::min(local.edge_m, local.horizon_m);
    if ((path[first] - path[last]).norm() > local.horizon_m) {
        return false;
    }
    if (first > 0) {
        local.forward = (path[first] - path[first - 1]).normalized();
    }
    const auto gap = search(map, query, path[first], path[last], local, deadline);
    if (!gap || !gap->final || Clock::now() >= deadline) {
        return false;
    }

    Route repaired;
    repaired.final = route.final;
    repaired.expanded = route.expanded + gap->expanded;
    repaired.raw_m.assign(path.begin(), path.begin() + first);
    repaired.raw_m.insert(repaired.raw_m.end(), gap->points_m.begin(), gap->points_m.end());
    repaired.raw_m.insert(repaired.raw_m.end(), path.begin() + last + 1, path.end());
    if (!simplify(map, query, options, repaired)) {
        return false;
    }
    route = std::move(repaired);
    return true;
}

}  // namespace motion_planner::navigation
