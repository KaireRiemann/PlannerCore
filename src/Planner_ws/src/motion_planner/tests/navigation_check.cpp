#include "planning/selection.hpp"
#include "planning/boundary.hpp"
#include "frontend/channel/diversity.hpp"
#include "runtime/navigation.hpp"
#include "planning/continuation.hpp"
#include "line_scene.hpp"
#include <algorithm>
#include <iostream>
#include <thread>

namespace {
using namespace motion_planner::navigation;
constexpr double start_s = 1000.0;
const Position target_m(4.5, 0.5, 0.5);

/** @brief 为四米窄通道夹具保留短程动态限制。
 * @return 与该测试固定障碍及预警时刻一致的独立参数。
 */
Settings narrowLimits() {
    Settings settings;
    settings.search.horizon_m = 5.0;
    settings.search.edge_m = 1.6;
    settings.reuse_m = 2.0;
    settings.cruise_m_s = 2.15;
    settings.max_speed_m_s = 2.6;
    settings.max_acceleration_m_s2 = 6.0;
    settings.max_jerk_m_s3 = 25.0;
    settings.snap_weight = 0.001;
    return settings;
}

/** @brief 无论是否启用 NDEBUG 均执行测试断言。
 * @param valid 被检条件。
 * @param message 非空静态诊断，借用至返回。
 */
void require(bool valid, const char *message) {
    if (!valid) {
        throw std::runtime_error(message);
    }
}

/** @brief 构造单行可通行证据，速度可显式缺失。
 * @param stamp_s 模拟绝对 ROS 秒。
 * @param hit 是否在单行通道中插入同帧命中。
 * @param measured 是否提供静止速度反馈。
 * @return 具有独立寿命的世界系快照。
 */
Sample scene(double stamp_s, bool hit = false, bool measured = true) {
    auto map = mapping::fixtures::lineScene(static_cast<std::uint64_t>(stamp_s * ns_per_s), hit);
    if (measured) {
        map.velocity_m_s = Position::Zero();
    }
    return std::make_shared<const mapping::planning::MapSample>(std::move(map));
}

/** @brief 在只有下侧能绕行的平面上核对终点搜索、局部接力与可见图的独立解析最短路。 */
void testLocalOptimum() {
    const auto map = mapping::fixtures::detourScene(static_cast<std::uint64_t>(start_s * ns_per_s));
    const Query query{map.stampNs(), static_cast<std::uint64_t>(ns_per_s), 0.2};
    const Position start_m(1, 0, 0);
    const Position end_m(6, 0, 0);
    auto options = narrowLimits().search;
    options.coarse_stride = 1;
    options.horizon_m = 6.0;
    options.forward = Position::UnitY();

    // 障碍要求至少下移再上移一格，理论下界为三条水平边和两条对角边。
    const double optimum_m = 3 + 2 * std::sqrt(2.0);
    for (const double target_x_m : {6.0, 21.0}) {
        const auto deadline = Clock::now() + std::chrono::seconds(1);
        const auto path = search(map, query, start_m, Position(target_x_m, 0, 0), options, deadline);
        require(path && path->final == (target_x_m == end_m.x()), "terminal flag");
        require(path->points_m.back() == end_m && path->expanded <= options.nodes, "relay endpoint");
        double length_m = 0;
        for (std::size_t index = 1; index < path->points_m.size(); ++index) {
            length_m += (path->points_m[index] - path->points_m[index - 1]).norm();
        }
        require(std::abs(length_m - optimum_m) < 1e-9, "nonminimal grid path");
    }

    // 两个中间点均可从起点直达，贪心会选第二个，最短折线应选第一个。
    Route route;
    const Position joint_m(3.5, -1, 0);
    route.raw_m = {start_m, joint_m, Position(4, -1.5, 0), end_m};
    require(buildCorridor(map, query, options, route, query.half_extent_m), "detour corridor");
    require(std::find(route.guide_m.begin(), route.guide_m.end(), joint_m) != route.guide_m.end(),
            "greedy visibility shortcut");
}

/** @brief 双侧已观测平面应发现两条绕障路线，时限到期不再扩展。 */
void testDiversity() {
    const auto map = mapping::fixtures::detourScene(static_cast<std::uint64_t>(start_s * ns_per_s), true);
    const Query query{map.stampNs(), static_cast<std::uint64_t>(ns_per_s), 0.2};
    const Position start_m(1, 0.5, 0);
    const Position end_m(7, 0.5, 0);
    SearchOptions options;
    options.coarse_stride = 1;
    const auto deadline = Clock::now() + std::chrono::seconds(1);

    // 第二次仅增加路径重合代价，仍须独立通过机体扫掠和最短可见弦剪枝。
    const auto first = search(map, query, start_m, end_m, options, deadline);
    require(first && first->final, "missing base route");
    options.avoid_m.push_back(first->points_m);
    const auto other = search(map, query, start_m, end_m, options, deadline);
    require(other && other->final, "missing second route");
    Route route;
    route.raw_m = other->points_m;
    require(simplify(map, query, options, route), "invalid detour");
    require(separated(map, query, first->points_m, route.guide_m), "duplicate channel");
    require(!separated(map, query, route.guide_m, route.guide_m), "self mismatch");

    // 旧直线中间新增障碍，仅在两端仍通行的结点之间绕行，不能丢失尾段。
    Route damaged;
    damaged.raw_m = {start_m, Position(2, 0.5, 0), Position(5, 0.5, 0), end_m};
    damaged.final = true;
    options.avoid_m.clear();
    require(repairPassage(map, query, options, deadline, damaged) && damaged.expanded > 0 &&
            damaged.guide_m.front() == start_m && damaged.guide_m.back() == end_m, "gap repair");
    require(!search(map, query, start_m, end_m, options, Clock::now()), "late search");
}

/** @brief 两侧绕行均要独立膨胀、优化和认证，重复弦可复用而不能跨快照继承。 */
void testCompetition() {
    auto settings = narrowLimits();
    settings.search.horizon_m = 10;
    settings.search.coarse_stride = 1;
    auto sample = std::make_shared<mapping::planning::MapSample>();
    sample->frame_id = "world";
    sample->map_id = "two-sided";
    sample->position_m = Position(1, 0.5, 0);
    sample->view = std::make_shared<const MapView>(
        mapping::fixtures::detourScene(static_cast<std::uint64_t>(start_s * ns_per_s), true));

    Request job;
    job.sample = sample;
    job.head.col(Location) = sample->position_m;
    job.goal_m = Position(7, 0.5, 0);
    job.generation = 1;
    job.switch_s = start_s + settings.lead_s;
    job.deadline = Clock::now() + std::chrono::seconds(2);
    Prefix prefix;
    prefix.points_m.push_back(sample->position_m);
    Stages stages;
    auto pool = branches(job, settings, prefix, stages);
    require(pool.size() == 2, "expected two passages");
    auto repeated = pool.front();
    std::vector<Route> cache;
    require(inflateBranch(job, settings, pool.front(), cache, stages), "primary inflation");
    require(inflateBranch(job, settings, repeated, cache, stages) && stages.shared_regions > 0,
            "duplicate CIRI expansion");

    // 两条已证轨迹中只交付一条；不将单通道或过期作业计为多次成功。
    const auto result = plan(job, settings);
    require(result.flight && result.isValid() && result.stages.solves == 2 &&
            result.stages.feasible == 2, "two verified curves");
    require(result.stages.trials.size() == 2 && result.stages.trials.front().first_clear &&
            result.stages.trials.back().best_step, "missing solver diagnostics");
    auto invalid = settings;
    invalid.job_solve_limit = 0;
    require(!invalid.isValid(), "missing job limit");
    invalid = settings;
    invalid.polish_steps = settings.pilot_steps;
    require(!invalid.isValid(), "empty refinement budget");
    // 以第一条解作为父轨，横向阻断应产生迟滞；预留制动后不允许继续施加旧轨吸引。
    Request rolling = job;
    rolling.previous = result.flight;
    rolling.parent = result.flight->parent + 1;
    const auto active = inspectActive(rolling, settings);
    require(active.isValid(), "lost verified carry");
    rolling.memory = result.memory;
    // 稳定段不会每个控制周期探索，等走过一条种子边再重连。
    Request revisited = rolling;
    revisited.switch_s += settings.search.edge_m / settings.cruise_m_s + control_period_s;
    revisited.head = result.flight->evaluate(revisited.switch_s);
    const auto replayed = plan(revisited, settings);
    require(replayed.memory.isValid() && replayed.stages.reconnected > 0 &&
            replayed.memory.explored_s, "lost alternative on new job");
    auto alternative = result.channels.front();
    if (alternative.selected) {
        alternative = result.channels.back();
    }
    require(switchCost(*result.flight, rolling, settings, active, alternative) > 0 &&
            alternative.switches, "no switching hysteresis");
    rolling.reuse_until_s = rolling.switch_s + settings.lead_s;
    const auto urgent = inspectActive(rolling, settings);
    require(!urgent.isValid() && switchCost(*result.flight, rolling, settings, urgent, alternative) == 0,
            "emergency switch penalty");

    int selected = 0;
    for (const auto &view : result.channels) {
        require(view.isValid(), "invalid channel snapshot");
        selected += view.selected;
    }
    require(selected == 1, "multiple winners");
    settings.solve_limit = 1;
    require(plan(job, settings).stages.solves == 1, "solve budget");
    job.deadline = Clock::now();
    const auto late = plan(job, settings);
    require(!late.flight && late.outcome == Outcome::Late, "late delivery");
}

/** @brief 验证视线剪枝不受种子边长截断，且障碍命中不能被直连跨越。 */
void testSightline() {
    const auto settings = narrowLimits();
    const Query query{static_cast<std::uint64_t>(start_s * ns_per_s),
                      static_cast<std::uint64_t>(settings.evidence_s * ns_per_s), settings.half_extent_m};
    const auto sample = scene(start_s);
    Route route;
    route.raw_m = {sample->position_m, Position(2.5, 0.65, 0.5), Position(3.5, 0.35, 0.5), target_m};
    require(buildCorridor(*sample->view, query, settings.search, route, settings.half_extent_m), "sightline");
    const Position midpoint = (sample->position_m + target_m) / 2;
    require(route.regions.size() == 2 && route.guide_m.at(1).isApprox(midpoint), "seed limited shortcut");

    // 同一条折线加入单帧障碍，禁止直接穿越。
    const auto blocked = scene(start_s, true);
    require(!buildCorridor(*blocked->view, query, settings.search, route, settings.half_extent_m), "cut through hit");
}

/** @brief 跨凸域只允许具有正净空的直通交叠，必须同时检查切面与包围盒。 */
void testShortcut() {
    const auto settings = narrowLimits();
    constexpr double radius_m = 0.1;
    Route route;
    route.raw_m = {Position(1.5, 0.5, 0.5), Position(2.5, 0.5, 0.5),
                   Position(3.5, 0.5, 0.5), target_m};
    route.guide_m = route.raw_m;
    route.regions = {{{Position(1, 0, 0), Position(3.3, 1, 1)}, {}},
                     {{Position(2.4, 0, 0), Position(3.6, 1, 1)}, {}},
                     {{Position(2.7, 0, 0), Position(5, 1, 1)}, {}}};
    auto touching = route;
    touching.regions.front().cuts.push_back({Position::UnitX(), 2.7});
    shortcutCorridors(touching, radius_m, settings.search.edge_m);
    require(touching.guide_m == route.guide_m && touching.regions.size() == route.regions.size(), "touching");

    // 内缩后仍有可用区间时，应保留首尾两域以及公共接点。
    shortcutCorridors(route, radius_m, settings.search.edge_m);
    require(route.isValid() && route.regions.size() == 2, "redundant corridor");
    const Position joint = route.guide_m.at(1);
    require(route.regions.front().contains(joint) && route.regions.back().contains(joint), "joint outside");
}

/** @brief 构造旧引导先向后再直达目标的拼接，在同一切换点择优且丢弃不再匹配的时长。 */
void testRouteChoice() {
    const auto settings = narrowLimits();
    Request job;
    job.sample = scene(start_s);
    job.goal_m = target_m;
    job.head.col(Location) = Position(2.5, 0.5, 0.5);
    job.switch_s = start_s + settings.lead_s;
    job.generation = 1;
    job.deadline = Clock::now() + std::chrono::seconds(2);

    // 旧前缀退回一格，接续搜索将再次穿过原点。
    Prefix prefix;
    prefix.points_m = {job.head.col(Location), job.sample->position_m};
    prefix.regions.push_back({{Position(1, 0, 0), Position(3, 1, 1)}, {}});
    prefix.length_m = 1.0;
    prefix.durations_s.push_back(1.0);
    prefix.retained_indices.push_back(0);
    Stages stages;
    auto pool = branches(job, settings, prefix, stages);
    require(!pool.empty(), "empty candidate pool");
    std::vector<Route> cache;
    require(inflateBranch(job, settings, pool.front(), cache, stages), "failed corridor");
    const auto &route = pool.front().route;
    prefix = pool.front().prefix;
    require(route.final && stages.comparisons >= 1 && stages.reroutes == 1, "kept U-turn");
    require(prefix.isValid() && prefix.durations_s.empty() && prefix.retained_indices.empty(), "stale timing");
    require(route.guide_m.at(1).x() > job.head.col(Location).x(), "first edge retreats");
}

/** @brief 在窄通道中验证轨迹接续、静止末端与新增障碍的扫掠复核。 */
void testTrajectory() {
    auto settings = narrowLimits();
    Request job;
    job.sample = scene(start_s);
    job.goal_m = target_m;
    job.head.col(Location) = job.sample->position_m;
    job.switch_s = start_s + settings.lead_s;
    job.generation = 1;
    job.deadline = Clock::now() + std::chrono::seconds(2);
    auto cancelled = settings;
    cancelled.search.cancellation = std::make_shared<std::atomic_bool>(true);
    const auto aborted = plan(job, cancelled);
    require(!aborted.flight && !aborted.stages.solves, "cancelled job ran");
    const auto initial = plan(job, settings);
    require(initial.isValid() && initial.flight && initial.flight->route.final, "first leg");

    // 按绝对时间截取非零速度，而非静止重启，检查四阶连接。
    const auto &flight = *initial.flight;
    const auto &standby = flight.prepared;
    require(standby && standby->braking && standby->parent == job.parent + 1 &&
            standby->review(*job.sample->view, settings, job.switch_s) == Verdict::Clear, "no standby");
    const double split_s = standby->start_s;
    require((standby->evaluate(split_s) - flight.evaluate(split_s)).norm() < 1e-7, "standby PVAJ");
    // 在光滑段内差分父轨 jerk，校验分离时间梯度中的最高阶项。
    const double middle_s = flight.ends_s.front() / 2;
    constexpr double delta_s = 1e-6;
    const Position snap = (flight.evaluateOffset(middle_s + delta_s).col(Jerk)
        - flight.evaluateOffset(middle_s - delta_s).col(Jerk)) / (2 * delta_s);
    require(flight.snap(middle_s).isApprox(snap, 1e-6), "braking time gradient");
    const double join_s = job.switch_s + flight.ends_s.back() / 3.0;
    job.head = flight.evaluate(join_s);
    job.switch_s = join_s;
    job.previous = initial.flight;
    job.parent = 1;
    const Query query{static_cast<std::uint64_t>(join_s * ns_per_s),
                      static_cast<std::uint64_t>(settings.evidence_s * ns_per_s), settings.half_extent_m};
    const auto carry = inspectActive(job, settings);
    require(carry.isValid() && (carry.path_m.front() - job.head.col(Location)).norm() < 1e-9,
            "carry time origin");
    auto whole = job;
    whole.switch_s = flight.start_s;
    whole.head = flight.evaluate(whole.switch_s);
    require(carry.value.snap_energy < quality(flight, whole, settings).snap_energy, "executed snap counted");
    const auto reused = continuation(job, settings, query);
    require(reused.isValid() && !reused.retained_indices.empty() && !reused.durations_s.empty(), "no reusable guide");
    const double knot_s = flight.start_s + flight.ends_s.front();
    require(std::abs(reused.durations_s.front() - (knot_s - join_s)) < 1e-9 &&
            (reused.points_m.back() - flight.evaluate(knot_s).col(Location)).norm() < 1e-9, "timing lost");
    // 只冻结真实结点。逐相位对比解析裁剪和旧曲线，包含非零入口导数。
    Branch tail{flight.route, reused};
    tail.route.guide_m.front() = reused.points_m.front();
    auto compact = settings;
    compact.search.edge_m = settings.half_extent_m;
    const auto fixed = freezePrefix(job, compact, tail);
    require(fixed && fixed->isValid(), "no exact prefix");
    for (int sample_index = 0; sample_index <= degree; ++sample_index) {
        const double elapsed_s = fixed->ends_s.back() * sample_index / degree;
        const auto original = flight.evaluateOffset(join_s - flight.start_s + elapsed_s);
        const State error = fixed->evaluateOffset(elapsed_s) - original;
        require(error.cwiseAbs().maxCoeff() < 1e-7, "inexact prefix PVAJ");
    }

    // 已经直达的终段，不能因为后台再次给出可行解而无增益地续接。
    Request refinement = job;
    refinement.refine_final = true;
    require(plan(refinement, settings).outcome == Outcome::KeptActive, "replaced straight final leg");
    require(flight.remainingLengthM(flight.start_s + flight.ends_s.back()) == 0, "length beyond end");
    job.reuse_until_s = join_s;
    require(continuation(job, settings, query).regions.empty(), "reused unsafe guide");
    job.reuse_until_s.reset();
    const auto next = plan(job, settings);
    require(next.flight && next.flight->channel_id == initial.flight->channel_id &&
            next.stages.warm_solves > 0 && next.stages.carry_verified, "unstable channel or timing");
    require(next.flight && job.head.col(Speed).norm() > settings.tolerance_m_s, "moving join");
    constexpr double tolerance = 1e-7;
    require((next.flight->evaluate(join_s) - job.head).cwiseAbs().maxCoeff() < tolerance, "PVAJ");
    const State terminal = flight.evaluate(flight.start_s + flight.ends_s.back());
    require((terminal.col(Location) - target_m).norm() < tolerance &&
            terminal.rightCols(State::ColsAtCompileTime - Speed).norm() < tolerance, "stop boundary");

    // 单次新命中即可阻止继续执行原曲线。
    const auto changed = scene(start_s, true);
    require(flight.review(*changed->view, settings, start_s) == Verdict::Blocked, "hit ignored");
    const auto prefix = flight.forecast(*changed->view, settings, flight.start_s);
    require(prefix.isValid() && prefix.verdict == Verdict::Blocked &&
            prefix.clear_until_s > flight.start_s + settings.lead_s &&
            prefix.interval_end_s - prefix.clear_until_s <= control_period_s, "forecast window");
    constexpr double obstacle_edge_m = 3.0;
    const double boundary_m = obstacle_edge_m - settings.half_extent_m;
    require(flight.evaluate(prefix.clear_until_s).col(Location).x() < boundary_m &&
            flight.evaluate(prefix.interval_end_s).col(Location).x() >= boundary_m, "missed first contact");
    const auto safe = brake(job, settings);
    require(safe && safe->braking && (safe->evaluate(join_s) - job.head).norm() < tolerance, "brake join");
}

/** @brief 按真实高速入口检查两段停车分支，验证其能在不足半秒的等速视距内停稳。 */
void testCruiseStop() {
    const Settings settings;
    Request stop;
    stop.sample = scene(start_s);
    stop.generation = 1;
    stop.switch_s = start_s;
    stop.head.col(Location) = stop.sample->position_m;
    stop.head.col(Speed) = settings.cruise_m_s * Position::UnitX();
    const auto backup = brake(stop, settings);
    require(backup && backup->ends_s.size() == 2, "expected two-piece stopping branch");

    // 复现长距离回程的短预警窗口，距离按恒速运动估计，只用于该直线回归。
    constexpr double warning_s = 0.47;
    const auto terminal = backup->evaluate(start_s + backup->ends_s.back());
    const double distance_m = (terminal.col(Location) - stop.head.col(Location)).norm();
    require(distance_m < settings.cruise_m_s * warning_s, "long braking distance");
    require(terminal.rightCols(State::ColsAtCompileTime - Speed).norm() < 1e-7, "nonzero stop");
    require((backup->evaluate(start_s) - stop.head).norm() < 1e-7, "braking discontinuity");
}

/** @brief 窄通道中带横向初速时，直线减速越界，偏移终点应能在证实区内停稳。 */
void testOffsetStop() {
    const Settings settings;
    Request stop;
    stop.sample = scene(start_s);
    stop.generation = 1;
    stop.switch_s = start_s;
    stop.head.col(Location) = Position(1.5, 0.73, 0.5);
    stop.head.col(Speed) = Position(4.0, 0.25, 0.0);
    require(!brake(stop, settings), "expected straight stop outside corridor");

    // 只有连续扫掠和端点导数同时符合要求才允许接管。
    const auto branch = offsetBrake(stop, settings);
    require(branch && branch->braking && branch->review(*stop.sample->view, settings, start_s) == Verdict::Clear,
            "no verified offset stop");
    const State terminal = branch->evaluate(start_s + branch->ends_s.back());
    require((branch->evaluate(start_s) - stop.head).norm() < 1e-7 &&
            terminal.rightCols(State::ColsAtCompileTime - Speed).norm() < 1e-7, "offset stop boundary");
}

/** @brief 独立核对一段幂基的起点，并恢复其右端状态。
 * @param block 归一化世界系位置升幂系数（米）。
 * @param span_s 物理时长（秒）。
 * @param previous 上一段末端的米秒制 PVAJ。
 * @return 同单位的本段末端状态，首端不连续时抛出断言异常。
 */
State checkedEnd(const Flight::Polynomial &block, double span_s, const State &previous) {
    constexpr double tolerance = 1e-7;
    State state = State::Zero();
    for (int rank = Location; rank <= Jerk; ++rank) {
        for (int power = rank; power <= degree; ++power) {
            double multiplier = 1;
            for (int order = 0; order < rank; ++order) {
                multiplier *= (power - order) / span_s;
            }
            const Position term = multiplier * block.row(power).transpose();
            if (power == rank) {
                require((term - previous.col(rank)).norm() < tolerance, "jerk stop discontinuity");
            }
            state.col(rank) += term;
        }
    }
    return state;
}

/** @brief 在同一物理试探点逐列检查附加变量对完整目标的导数。
 * @param problem 已绑定边界的世界系七次问题，导数与目标均使用同一冻结地图。
 * @return 相对中心差分的最大缩放误差，分母至少为一。
 */
double boundaryError(const Problem &problem) {
    motion_planner::optimization::Objective<degree> objective(problem);
    Problem::Curve::Gradient gradient;
    auto trial = problem.guide;
    constexpr double probe = 0.2;
    constexpr double step = 1e-6;
    trial.boundary.setConstant(probe);
    objective.evaluate(trial, gradient);
    const Eigen::VectorXd analytic = objective.boundaryGradient();

    // 改动一列后还原，其余内点、时长及附加变量保持不变。
    double error = 0;
    for (Eigen::Index column = 0; column < analytic.size(); ++column) {
        trial.boundary(column) = probe + step;
        const double plus = objective.evaluate(trial, gradient).total();
        trial.boundary(column) = probe - step;
        const double minus = objective.evaluate(trial, gradient).total();
        trial.boundary(column) = probe;
        const double numeric = (plus - minus) / (2 * step);
        require(std::isfinite(numeric), "invalid finite difference");
        error = std::max(error, std::abs(numeric - analytic(column)) / std::max(1.0, std::abs(numeric)));
    }
    return error;
}

/** @brief 局部出口的解析梯度应包含主段伴随和停车代价，整轨仍以静止结束。 */
void testLocalExit() {
    auto settings = narrowLimits();
    settings.search.horizon_m = 2.8;
    Request job;
    job.generation = 1;
    job.sample = scene(start_s);
    job.switch_s = start_s + settings.lead_s;
    job.goal_m = target_m;
    job.head.col(Location) = job.sample->position_m;
    job.deadline = Clock::now() + std::chrono::seconds(2);
    const auto result = plan(job, settings);
    const auto &flight = result.flight;
    require(flight && !flight->route.final && flight->exit_speed_m_s > 0, "no moving exit");

    // 独立恢复每段两侧 PVAJ，验证运动出口、最后走廊和静止端点。
    constexpr double tolerance = 1e-7;
    State state = job.head;
    double begin_s = 0;
    for (std::size_t piece = 0; piece < flight->ends_s.size(); ++piece) {
        if (piece + 1 == flight->ends_s.size()) {
            require(std::abs(state.col(Speed).norm() - flight->exit_speed_m_s) < tolerance, "exit speed");
        }
        state = checkedEnd(flight->coefficients[piece], flight->ends_s[piece] - begin_s, state);
        begin_s = flight->ends_s[piece];
    }
    require(state.rightCols<Jerk>().norm() < tolerance &&
            state.col(Location).isApprox(flight->route.guide_m.back(), tolerance), "moving terminal");

    // 用同一映射差分物理目标。移除停车段后只保留一个主段。
    Branch branch{flight->route, {}};
    const auto exit = splitExit(branch, settings);
    require(exit && branch.route.regions.size() == 1, "exit fixture");
    Problem problem;
    problem.head = job.head;
    problem.tail.col(Location) = branch.route.guide_m.back();
    problem.policy = dynamics(settings);
    problem.corridors.push_back(halfSpaces(branch.route.regions.front()));
    problem.guide.durations_s = Eigen::VectorXd::Constant(1, flight->ends_s.front());
    problem.guide.boundary = Eigen::VectorXd::Zero(1);
    exit->bind(problem);
    const double error = boundaryError(problem);
    std::cout << "exit_gradient_error=" << error << std::endl;
    require(error < tolerance, "exit gradient");

    // 故意污染软副本，验证求解及最终恢复统一使用硬问题的边界定义。
    auto soft = problem;
    soft.boundary = [](double, const Eigen::VectorXd &, auto &) {
        throw std::logic_error("inconsistent soft boundary");
    };
    motion_planner::optimization::VerifiedSolver<degree> probe_solver(soft, problem, {});
    require(probe_solver.solve().isValid(), "boundary authority");

    // 从真实父段取非零 PVAJ，同一目标函数中同时差分分离时刻及三个停点坐标。
    const double span_s = flight->ends_s.front();
    const Fork fork{flight, span_s / 4, span_s / 2, settings.half_extent_m};
    require(fork.isValid(), "invalid brake fork");
    problem.boundary = fork;
    problem.guide.boundary = Eigen::VectorXd::Zero(Fork::Count);
    problem.tail.col(Speed).setZero();
    const double fork_error = boundaryError(problem);
    std::cout << "fork_gradient_error=" << fork_error << std::endl;
    require(fork_error < tolerance, "fork gradient");

    settings.variable_exit = false;
    const auto fixed = plan(job, settings);
    require(fixed.flight && fixed.flight->exit_speed_m_s == 0, "fixed exit");
}

/** @brief 对正在加速的非零 PVAJ，逐个核对紧凑制动的接缝、停车状态和障碍拒绝。 */
void testJerkStop() {
    const Settings settings;
    Request job;
    job.generation = 1;
    job.sample = scene(start_s);
    job.switch_s = start_s;
    job.head.col(Location) = job.sample->position_m;
    job.head.col(Speed) = Position(2.6, 0, 0);
    job.head.col(Acceleration) = Position(8.0, 0, 0);
    job.head.col(Jerk) = Position(-2.0, 0, 0);
    const auto flight = jerkStop(job, settings);
    require(flight && flight->braking && flight->isValid(), "missing compact stop");

    // 用每段独立的右端点幂基核对下一段起点，避免仅验证左右同一次 evaluate 调用。
    constexpr double tolerance = 1e-7;
    State previous = job.head;
    double begin_s = 0;
    for (std::size_t piece = 0; piece < flight->ends_s.size(); ++piece) {
        const double span_s = flight->ends_s[piece] - begin_s;
        previous = checkedEnd(flight->coefficients[piece], span_s, previous);
        begin_s = flight->ends_s[piece];
    }
    require(previous.rightCols(State::ColsAtCompileTime - Speed).norm() < tolerance, "stop residual");
    // 把停车点平移进障碍内部，保持首端在障碍前，验证拒绝来自实际穿越。
    const double obstacle_center_m = 3.5;
    job.head.col(Location).x() += obstacle_center_m - previous.col(Location).x();
    require(job.head.col(Location).x() + settings.half_extent_m < 3, "bad stop fixture");
    job.sample = scene(start_s, true);
    require(!jerkStop(job, settings), "compact stop crossed obstacle");
}

/** @brief 冻结仿真时刻等待异步求解返回，不让主机调度决定仿真截止时间。
 * @param[in,out] controller 单线程控制实例。
 * @param sample 同一地图与里程计。
 * @param now_s 固定 ROS 秒。
 */
void collectJob(Navigation &controller, const Sample &sample, double now_s) {
    const auto deadline = Clock::now() + std::chrono::seconds(2);
    while (controller.status().planning && Clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        controller.tick(sample, now_s);
    }
    require(Clock::now() < deadline, "worker timeout");
}

/** @brief 验证正常帧按进展抑制重算，新命中立即唤醒；暂停时到期新图不能丢失停车分支。 */
void testScheduling() {
    auto settings = narrowLimits();
    settings.search.horizon_m = 2.8;
    const auto sample = scene(start_s);
    const double launch_s = start_s + settings.lead_s;
    for (const bool incremental : {false, true}) {
        settings.incremental_schedule = incremental;
        Navigation controller(settings);
        controller.setGoal(target_m);
        controller.tick(sample, start_s);
        collectJob(controller, sample, start_s);
        controller.tick(scene(launch_s), launch_s);
        const auto &status = controller.status();
        require(status.executing && status.planning != incremental, "progress gate");
        if (!incremental) {
            continue;
        }
        require(status.cycle.skipped, "no skip telemetry");
        controller.tick(scene(launch_s, true), launch_s);
        require(status.hazard && status.urgent_attempts == 1, "hazard suppressed");
    }

    // 在分离时刻同时到达新图和实测 PVA，必须切入此前已锁定的停车段。
    Navigation controller(narrowLimits());
    controller.setGoal(target_m);
    controller.tick(sample, start_s);
    collectJob(controller, sample, start_s);
    controller.tick(sample, launch_s);
    controller.pause(true);
    controller.tick(sample, launch_s);
    const auto &status = controller.status();
    const auto stop = status.backup;
    require(stop && status.executing, "no pause reserve");
    auto measured = std::make_shared<mapping::planning::MapSample>(*scene(stop->start_s));
    const auto state = status.executing->evaluate(stop->start_s);
    measured->position_m = state.col(Location);
    measured->velocity_m_s = state.col(Speed);
    controller.tick(measured, stop->start_s);
    require(status.executing == stop && status.brakes == 1 && !status.revoked, "pause branch lost");
}

/** @brief 验证远端阻塞后可多次失败，旧轨保持至预定停车时刻，持续阻塞不推迟制动。 */
void testDelayedStop() {
    auto settings = narrowLimits();
    settings.lead_s = 0.1;
    Navigation controller(settings);
    const auto first = scene(start_s);
    controller.setGoal(target_m);
    controller.tick(first, start_s);
    collectJob(controller, first, start_s);
    const double launch_s = start_s + settings.lead_s;
    controller.tick(first, launch_s);
    const auto original = controller.status().executing;
    require(original && original->route.final, "no committed leg");

    // 通道被切断，规划器找不到前向进展，但近端仍能安全制动。
    const auto hit = scene(launch_s, true);
    controller.tick(hit, launch_s);
    const auto backup = controller.status().backup;
    require(backup && backup->start_s > launch_s + settings.lead_s, "premature brake");
    collectJob(controller, hit, launch_s);
    controller.tick(hit, launch_s + handoff_guard_s);
    const auto &status = controller.status();
    require(status.executing == original && status.urgent_attempts >= 2 &&
            status.rejected > 0 && !status.brakes, "retry lost active leg");

    // 从原轨迹生成同戳反馈，再跨过预定切换点。没有新地图也必须切换。
    const double due_s = backup->start_s;
    const double before_s = due_s - control_period_s;
    auto measured = std::make_shared<mapping::planning::MapSample>(*scene(before_s, true));
    const State expected = original->evaluate(before_s);
    measured->position_m = expected.col(Location);
    measured->velocity_m_s = expected.col(Speed);
    controller.tick(measured, before_s);
    require(status.executing == original && status.backup == backup, "brake deadline shifted");
    const auto output = controller.tick(measured, due_s);
    require(output && status.executing == backup && status.brakes == 1 && !status.revoked &&
            (original->evaluate(due_s) - *output).norm() < 1e-7, "brake lost continuity");
}

/** @brief 旧轨远端突发命中时，已经等候接管且避开命中的新目标轨迹仍应优先执行。 */
void testPendingHandoff() {
    auto settings = narrowLimits();
    Navigation controller(settings);
    const auto first = scene(start_s);
    controller.setGoal(target_m);
    controller.tick(first, start_s);
    collectJob(controller, first, start_s);
    const double launch_s = start_s + settings.lead_s;
    controller.tick(first, launch_s);

    // 在同一条窄通道内提前更换目标，保证新终点在阻塞区之前。
    controller.setGoal(Position(2.5, 0.5, 0.5));
    controller.tick(first, launch_s);
    collectJob(controller, first, launch_s);
    const auto pending = controller.status().scheduled;
    require(pending && pending->route.final, "retarget was not scheduled");
    auto hit = scene(launch_s, true);
    controller.tick(hit, launch_s);
    require(controller.status().hazard && controller.status().scheduled == pending,
            "valid pending leg overwritten");
    controller.tick(hit, pending->start_s);
    const auto &status = controller.status();
    require(status.executing == pending && status.recoveries == 1 && !status.brakes && !status.revoked,
            "prefix handoff failed");
}

/** @brief 参考刚停车时不能用末端之前的静止样本提前驻留或重新起飞。 */
void testDelayedTerminalFeedback() {
    const auto settings = narrowLimits();
    Navigation controller(settings);
    const auto first = scene(start_s);
    controller.setGoal(target_m);
    controller.tick(first, start_s);
    collectJob(controller, first, start_s);
    controller.tick(first, start_s + settings.lead_s);
    const auto flight = controller.status().executing;
    require(flight && flight->route.final, "missing terminal");
    const double end_s = flight->start_s + flight->ends_s.back();

    // 里程计晚一帧到达。实际位置虽已进入容差，采样仍在末端之前。
    auto delayed = std::make_shared<mapping::planning::MapSample>(*scene(end_s - control_period_s));
    delayed->position_m = target_m;
    controller.tick(delayed, end_s);
    require(controller.status().phase == Phase::Stopping && !controller.status().planning,
            "settled on stale odometry");
    auto fresh = std::make_shared<mapping::planning::MapSample>(*scene(end_s + control_period_s));
    fresh->position_m = target_m;
    controller.tick(fresh, end_s + control_period_s);
    require(controller.status().phase == Phase::Settling, "no fresh terminal dwell");
}

/** @brief 若当前机体已落入新增占据区域，任何停车轨都不应获得执行许可。 */
void testEmergency() {
    auto settings = narrowLimits();
    Navigation controller(settings);
    const auto sample = scene(start_s);
    controller.setGoal(target_m);
    controller.tick(sample, start_s);
    collectJob(controller, sample, start_s);
    const double launch_s = start_s + settings.lead_s;
    controller.tick(sample, launch_s);
    const auto active = controller.status().executing;
    require(active && active->route.final, "missing emergency test leg");

    // 将一次新命中放在执行参考自身，检查故障不会被后续空闲帧自动解除。
    const double mid_s = launch_s + active->ends_s.back() / 2.0;
    auto blocked = std::make_shared<mapping::planning::MapSample>(*scene(mid_s, true));
    blocked->position_m = active->evaluate(mid_s).col(Location);
    blocked->velocity_m_s = active->evaluate(mid_s).col(Speed);
    require(!controller.tick(blocked, mid_s), "issued invalid reference");
    const auto &status = controller.status();
    require(status.phase == Phase::Fault && status.emergencies == 1 && status.revoked == 1 &&
            !status.executing && !status.backup, "unverified emergency recovery");
    require(!controller.tick(scene(mid_s), mid_s) && status.phase == Phase::Fault, "fault not latched");
    controller.setGoal(sample->position_m);
    require(status.goal_m && *status.goal_m == target_m && !controller.resetFault(blocked, mid_s),
            "fault bypassed by click or stale data");
    const double reset_s = mid_s + settings.lead_s;
    require(controller.resetFault(scene(reset_s), reset_s) && !status.goal_m &&
            status.phase == Phase::WaitGoal, "explicit reset failed");
}

/** @brief 验证近处目标命中时等待新证据，禁止在障碍边缘反复提交短轨或误报到达。 */
void testBlockedGoal() {
    const Settings settings;
    Navigation controller(settings);
    const Position blocked_m(3.5, 0.5, 0.5);
    controller.setGoal(blocked_m);
    controller.tick(scene(start_s, true), start_s);
    const auto &status = controller.status();
    require(status.phase == Phase::GoalBlocked && !status.planning && !status.executing, "blocked goal launched");

    // 同一目标恢复通行时不要求操作者再次点击。
    const double retry_s = start_s + settings.replan_s;
    const auto free = scene(retry_s);
    controller.tick(free, retry_s);
    require(status.planning, "goal did not reopen");
    collectJob(controller, free, retry_s);
    require(status.scheduled && status.scheduled->route.final && status.generation == 1, "lost reopened goal");
}

/** @brief 物理包络可达而额外搜索余量受限时，直接使用真实终点。 */
void testTightGoal() {
    const auto settings = narrowLimits();
    Request job;
    job.sample = scene(start_s);
    job.goal_m = Position(4.5, 0.75, 0.5);
    job.head.col(Location) = job.sample->position_m;
    job.switch_s = start_s + settings.lead_s;
    job.generation = 1;
    job.deadline = Clock::now() + std::chrono::seconds(2);

    // 终点邻接一侧未知格，0.20 米可通而 0.34 米不足。
    Prefix prefix;
    prefix.points_m.push_back(job.sample->position_m);
    Stages stages;
    auto pool = branches(job, settings, prefix, stages);
    require(!pool.empty(), "empty candidate pool");
    std::vector<Route> cache;
    require(inflateBranch(job, settings, pool.front(), cache, stages), "failed corridor");
    const auto &route = pool.front().route;
    prefix = pool.front().prefix;
    require(route.final && route.guide_m.back() == job.goal_m, "missed reachable terminal");
}

/** @brief 验证旧请求失效、静止确认、暂停取消和地图看门狗。 */
void testSupervisor() {
    auto settings = narrowLimits();
    Navigation controller(settings);
    const auto sample = scene(start_s);
    controller.setGoal(target_m);
    controller.tick(std::make_shared<mapping::planning::MapSample>(), start_s);
    require(controller.status().phase == Phase::WaitInput, "missing view");
    controller.tick(scene(start_s, false, false), start_s);
    require(controller.status().phase == Phase::WaitInput, "velocity required");
    controller.tick(sample, start_s);
    require(controller.status().planning, "async planning");
    controller.pause(true);
    controller.tick(sample, start_s);
    require(controller.status().phase == Phase::Paused, "pause");
    controller.pause(false);
    controller.setGoal(sample->position_m);
    controller.tick(sample, start_s);
    require(controller.status().phase == Phase::Settling, "retarget");

    // 禁止用控制轮询代替两次实测。到达后保持目标，撤销才回到等待。
    controller.tick(sample, start_s + settings.timeout_s);
    require(controller.status().phase == Phase::Settling, "repeated frame");
    const double arrived_s = start_s + settings.settle_s;
    controller.tick(scene(arrived_s), arrived_s);
    require(controller.status().phase == Phase::Arrived && controller.status().sequence == 0, "stale result");
    const auto generation = controller.status().generation;
    controller.setGoal(sample->position_m);
    controller.tick(scene(arrived_s), arrived_s);
    require(controller.status().generation == generation + 1 && controller.status().phase == Phase::Settling,
            "arrived goal cannot be issued twice");
    controller.cancel();
    controller.tick(scene(arrived_s), arrived_s);
    require(controller.status().phase == Phase::WaitGoal, "cancel");
    controller.tick(nullptr, arrived_s);
    require(controller.status().phase == Phase::WaitInput, "missing stream");
    controller.tick(sample, start_s);
    require(controller.status().phase == Phase::Fault, "clock reversal");
}

}  // namespace

/** @brief 无 ROS master 的闭环组件回归。
 * @return 所有复核通过返回零，异常返回一。
 */
int main() {
    try {
        testLocalOptimum();
        testDiversity();
        testCompetition();
        testSightline();
        testShortcut();
        testRouteChoice();
        testTrajectory();
        testCruiseStop();
        testOffsetStop();
        testJerkStop();
        testLocalExit();
        testSupervisor();
        testBlockedGoal();
        testTightGoal();
        testScheduling();
        testDelayedStop();
        testPendingHandoff();
        testDelayedTerminalFeedback();
        testEmergency();
        return 0;
    } catch (const std::exception &error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
