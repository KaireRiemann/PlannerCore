#include "planning/flight.hpp"
#include "config/offline.hpp"
#include "optimization/parameterization/guide.hpp"
#include "optimization/solver/verified.hpp"

namespace motion_planner::navigation {
namespace {
using Problem = optimization::Problem<degree>;

/** @brief 将参考点闭盒转换为世界系外法向半空间，不重复膨胀机体。
 * @param box 已证实的单段安全盒，单位米。
 * @return 后端位置约束，值持有各平面。
 */
optimization::Corridor halfSpaces(const Box &box) {
    optimization::Corridor planes;
    for (int axis = 0; axis < Position::RowsAtCompileTime; ++axis) {
        planes.push_back({Position::Unit(axis), -box.upper_m(axis)});
        planes.push_back({-Position::Unit(axis), box.lower_m(axis)});
    }
    return planes;
}

/** @brief 将每个 Mapping 安全盒绑定到一段物理时间，保留运动中非零首端导数。
 * @param route 已简化的可行折线与走廊。
 * @param head 未来切换时刻的世界系 PVAJ。
 * @param solve 时间尺度及求解预算。
 * @return 时长种子有效时返回硬约束问题，否则为空。
 */
std::optional<Problem> bindRoute(const Route &route, const State &head, const optimization::SolveOptions &solve) {
    Problem request;
    request.head = head;
    request.tail.col(Location) = route.guide_m.back();
    request.policy = optimization::replayPolicy<degree>();
    for (const auto &box : route.boxes) {
        request.corridors.push_back(halfSpaces(box));
    }

    // 优先按端速和转角分时。逆向急转时以静止包络估计时长，真实边界不变。
    optimization::GuidePath guide;
    guide.samples_m.resize(route.guide_m.size(), Position::RowsAtCompileTime);
    for (optimization::Index row = 0; row < guide.samples_m.rows(); ++row) {
        guide.samples_m.row(row) = route.guide_m[row].transpose();
        guide.knots.push_back(row);
    }
    auto timed = optimization::reserveForReplay(request);
    auto seed = optimization::makeGuide(timed, guide, solve.minimum_s, solve.cruise_fraction);
    if (!seed) {
        timed.head.col(Speed).setZero();
        seed = optimization::makeGuide(timed, guide, solve.minimum_s, solve.cruise_fraction);
    }
    if (!seed) {
        return std::nullopt;
    }
    request.guide = std::move(*seed);
    return request;
}

/** @brief 保存精确执行系数和地图复核需要的七次 Bernstein 控制点。
 * @param request 同一任务与切换时间。
 * @param route 安全走廊和前端路径，转移给候选。
 * @param problem 硬约束和两端物理状态。
 * @param state 已按原始硬限复核的解。
 * @param iterations 求解步数。
 * @param braking 是否为当前时刻接管的制动段。
 * @return 不再借用求解器工作区的不可变计划。
 */
Plan bake(const Request &request, Route route, const Problem &problem, const optimization::Variables &state,
          int iterations, bool braking) {
    auto flight = std::make_shared<Flight>();
    flight->start_s = request.switch_s;
    flight->parent = request.parent;
    flight->generation = request.generation;
    flight->route = std::move(route);
    flight->iterations = iterations;
    flight->braking = braking;

    // 保存相对秒数，避免从两个大时间戳相减恢复小段时长。
    Problem::Curve curve;
    curve.generate(state.points_m, problem.head, problem.tail, state.durations_s);
    const optimization::Operators extraction(degree, optimization::Position, 0);
    double elapsed_s = 0.0;
    for (optimization::Index piece = 0; piece < state.durations_s.size(); ++piece) {
        elapsed_s += state.durations_s(piece);
        flight->ends_s.push_back(elapsed_s);
        const auto &coefficients = curve.normalizedCoefficients()[piece];
        flight->coefficients.push_back(coefficients);
        const optimization::Points polygon = extraction.tree.front() * coefficients;
        auto &controls = flight->polygons.emplace_back();
        for (int row = 0; row <= degree; ++row) {
            controls[row] = polygon.row(row).transpose();
        }
    }
    return flight;
}

/** @brief 在同一截止时间内完成搜索和连续硬复核。
 * @param job 冻结规划请求。
 * @param settings 本次仿真策略。
 * @return 经原始地图验证的停车候选，失败携带阶段原因。
 */
Result generate(const Request &job, const Settings &settings) {
    const auto &view = *job.sample->view;
    const Query query{static_cast<std::uint64_t>(std::ceil(job.switch_s * ns_per_s)),
                      static_cast<std::uint64_t>(settings.evidence_s * ns_per_s), settings.half_extent_m};
    // 优先远离观测边界，附加搜索余量不能使真实包络可行的窄门永久不可达。
    auto preferred = query;
    preferred.half_extent_m += settings.search_margin_m;
    auto route = search(view, preferred, job.head.col(Location), job.goal_m, settings.search, job.deadline);
    if (!route && settings.search_margin_m > 0) {
        route = search(view, query, job.head.col(Location), job.goal_m, settings.search, job.deadline);
    }
    if (!route) {
        return {nullptr, Outcome::SearchFailed};
    }

    // 优化使用软收紧副本，验收使用原始盒、速度、加速度及 jerk。
    optimization::SolveOptions solve;
    solve.budget.deadline = job.deadline;
    solve.metric = settings.metric;
    auto problem = bindRoute(*route, job.head, solve);
    if (!problem) {
        return {nullptr, Outcome::SeedFailed};
    }
    const auto soft = optimization::reserveForReplay(*problem);
    const auto solution = optimization::VerifiedSolver<degree>(soft, *problem, solve).solve();
    if (!solution.isValid()) {
        return {nullptr, Outcome::Infeasible};
    }

    // 每条局部计划自带静止末端，滚动接续失败时可沿已验证的剩余段停车。
    const auto flight = bake(job, std::move(*route), *problem, solution.best->physical, solution.iterations, false);
    if (!flight->isValid() || flight->review(view, settings, job.switch_s) != Verdict::Clear) {
        return {nullptr, Outcome::Unverified};
    }
    return {flight, Outcome::Ready};
}
}  // namespace

Result plan(const Request &job, const Settings &settings) {
    if (!job.isValid() || !settings.isValid()) {
        return {};
    }
    const auto start = Clock::now();
    Result result = generate(job, settings);
    const auto finish = Clock::now();
    if (finish >= job.deadline) {
        result = {nullptr, Outcome::Late};
    }
    result.elapsed_ms = std::chrono::duration<double, std::milli>(finish - start).count();
    return result;
}

Plan brake(const Request &job, const Settings &settings) {
    if (!job.isValid() || !settings.isValid()) {
        return {};
    }

    // 五次 Hermite 速度由初始 v、a、j 衰减到静止，积分给出停车位移。
    Problem request;
    request.head = job.head;
    request.policy = optimization::replayPolicy<degree>();
    request.guide.points_m.resize(0, Position::RowsAtCompileTime);
    const auto &map = *job.sample->view;
    const auto start = job.head.col(Location);
    constexpr double minimum_s = 0.3;
    constexpr double increment_s = 0.1;
    constexpr double maximum_s = 1.8;
    constexpr int check_depth = 10;
    for (double span_s = minimum_s; span_s <= maximum_s; span_s += increment_s) {
        const Position stop = start + span_s * (job.head.col(Speed) / 2.0 +
            span_s * (job.head.col(Acceleration) / 10.0 + span_s * job.head.col(Jerk) / 120.0));
        const Query query{static_cast<std::uint64_t>(std::ceil((job.switch_s + span_s) * ns_per_s)),
                          static_cast<std::uint64_t>(settings.evidence_s * ns_per_s), settings.half_extent_m};
        const auto box = map.inflateSeed(start, stop, settings.search.expansion_m, query);
        if (!box) {
            continue;
        }

        // 只在整盒、解析样条及最终扫掠均通过时允许接管。
        request.tail.col(Location) = stop;
        request.guide.durations_s = Eigen::VectorXd::Constant(1, span_s);
        request.corridors.assign(1, halfSpaces(*box));
        Problem::Curve curve;
        curve.generate(request.guide.points_m, request.head, request.tail, request.guide.durations_s);
        if (optimization::verify(request, curve.normalizedCoefficients(), request.guide.durations_s,
                                 check_depth) != optimization::Check::Clear) {
            continue;
        }
        Route route{{start, stop}, {start, stop}, {*box}};
        const auto flight = bake(job, std::move(route), request, request.guide, 0, true);
        if (flight->isValid() && flight->review(map, settings, job.switch_s) == Verdict::Clear) {
            return flight;
        }
    }
    return {};
}

}  // namespace motion_planner::navigation
