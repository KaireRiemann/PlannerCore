#include "core/solve.hpp"
#include "planning/flight.hpp"
#include "optimization/parameterization/guide.hpp"

namespace forest {
namespace {

/** @brief 固定森林规划器的米秒制动力学和正则项。
 * @return 七次最小 snap 的硬约束副本。
 */
opt::Policy dynamics() {
    const nav::Settings settings;
    opt::Policy policy;
    policy.speed_m_s = settings.max_speed_m_s;
    policy.acceleration_m_s2 = settings.max_acceleration_m_s2;
    policy.jerk_m_s3 = settings.max_jerk_m_s3;
    policy.weights.energy = settings.snap_weight;
    policy.weights.time = 10;
    const double edge_m = nav::SearchOptions{}.edge_m;
    const double segment_cost = policy.weights.time * edge_m / settings.cruise_m_s;
    constexpr double ratio_fraction = 0.05;
    policy.weights.attraction = segment_cost / (edge_m * edge_m);
    policy.weights.time_ratio = segment_cost * ratio_fraction;

    // 使用硬限归一化罚重，收紧软限时保持相同系数。
    constexpr double motion_weight = 1500;
    policy.weights.penalty[opt::Position] = 2e4;
    const auto limits = policy.limitsSquared();
    for (int rank = opt::Velocity; rank < opt::RankCount; ++rank) {
        policy.weights.penalty[rank] = motion_weight / limits[rank];
    }
    return policy;
}

/** @brief 提取世界系闭盒的六个半空间。
 * @param bounds 机体中心允许范围，单位米。
 * @return 单位外法向及米制偏移。
 */
opt::Corridor planes(const nav::Box &bounds) {
    opt::Corridor result;
    for (int axis = 0; axis < nav::Position::RowsAtCompileTime; ++axis) {
        result.push_back({nav::Position::Unit(axis), -bounds.upper_m(axis)});
        result.push_back({-nav::Position::Unit(axis), bounds.lower_m(axis)});
    }
    return result;
}

/** @brief 仅根据折线绕行增量选取合并位置，不使用最终解信息。
 * @param points 含首尾的米制折线。
 * @return 最小增量的首个内点序号，单段无内点时为空。
 */
std::optional<std::size_t> redundant(const nav::Path &points) {
    std::optional<std::size_t> selected;
    double minimum_m = std::numeric_limits<double>::infinity();
    for (std::size_t row = 1; row + 1 < points.size(); ++row) {
        const double arc_m = (points[row] - points[row - 1]).norm()
            + (points[row + 1] - points[row]).norm();
        const double extra_m = arc_m - (points[row + 1] - points[row - 1]).norm();
        if (extra_m < minimum_m) {
            selected = row;
            minimum_m = extra_m;
        }
    }
    return selected;
}

/** @brief 统一速度包络、内点与硬限，只有绑定问题接收非空的逐段平面集合。
 * @param guide_m 世界系引导线（米）。
 * @param workspace 机体中心允许范围。
 * @param mode 绑定或解绑模式。
 * @param regions 绑定时与每条弦对应的凸域。
 * @return 具有有效初值的问题，非法折线抛异常。
 */
Problem initialize(const nav::Path &guide_m, const nav::Box &workspace, Mode mode,
                   const std::vector<nav::Polytope> &regions) {
    if (guide_m.size() < 2) {
        throw std::invalid_argument("empty path");
    }
    Problem problem;
    problem.policy = dynamics();
    problem.head.col(opt::Position) = guide_m.front();
    problem.tail.col(opt::Position) = guide_m.back();

    // 保留完整的采样折线做速度包络，合并只删除插值约束，初始总时长不变。
    opt::GuidePath path;
    const auto skip = mode == Mode::Compact ? redundant(guide_m) : std::nullopt;
    path.samples_m.resize(guide_m.size(), nav::Position::RowsAtCompileTime);
    for (std::size_t row = 0; row < guide_m.size(); ++row) {
        path.samples_m.row(row) = guide_m[row].transpose();
        if (skip != row) {
            path.knots.push_back(row);
        }
    }

    // 解绑组仅保留全图边界，段号不参与场的查询和证明。
    if (regions.empty()) {
        problem.corridors.assign(path.knots.size() - 1, planes(workspace));
    } else {
        for (const auto &region : regions) {
            auto &cell = problem.corridors.emplace_back(planes(region.bounds));
            for (const auto &cut : region.cuts) {
                cell.push_back({cut.normal, -cut.limit_m});
            }
        }
    }
    const auto seed = opt::makeGuide(problem, path, opt::SolveOptions{}.minimum_s,
                                     nav::Settings{}.cruise_m_s / problem.policy.speed_m_s);
    if (!seed) {
        throw std::invalid_argument("invalid guide");
    }
    problem.guide = *seed;
    return problem;
}
}

Problem freeProblem(const nav::Path &guide_m, const nav::Box &workspace) {
    return initialize(guide_m, workspace, Mode::Field, {});
}

Problem prepare(const nav::Route &route, const nav::Box &workspace, Mode mode) {
    if (!route.isValid()) {
        throw std::invalid_argument("invalid route");
    }
    if (mode == Mode::Field || mode == Mode::Compact) {
        return initialize(route.guide_m, workspace, mode, {});
    }
    return initialize(route.guide_m, workspace, mode, route.regions);
}
}
