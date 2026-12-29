#include "planning/selection.hpp"
#include "planning/continuation.hpp"
#include "optimization/cost/arc_length.hpp"
#include "optimization/parameterization/guide.hpp"
#include "optimization/solver/verified.hpp"

namespace motion_planner::navigation {
namespace {
using Problem = optimization::Problem<degree>;

/** @brief 在线归一化代价与运动硬限，停车和普通轨迹共享同一物理模型。
 * @param settings 已校验的米、秒制运行参数。
 * @return 七次最小 snap 问题使用的独立策略副本。
 */
optimization::Policy dynamics(const Settings &settings) {
    optimization::Policy policy;
    policy.speed_m_s = settings.max_speed_m_s;
    policy.acceleration_m_s2 = settings.max_acceleration_m_s2;
    policy.jerk_m_s3 = settings.max_jerk_m_s3;
    policy.weights.energy = settings.snap_weight;
    policy.weights.time = time_weight;
    // 以一段巡航时间的代价为基准，抑制反复热启动后内点挤在一起或大幅偏离引导。
    const double segment_cost = policy.weights.time * settings.search.edge_m / settings.cruise_m_s;
    policy.weights.attraction = segment_cost / (settings.search.edge_m * settings.search.edge_m);
    constexpr double ratio_weight_fraction = 0.05;
    policy.weights.time_ratio = segment_cost * ratio_weight_fraction;

    // 导数残差为平方范数之差，按各阶物理上限平方归一罚重。
    constexpr double motion_weight = 1500.0;
    constexpr double position_weight = 2e4;
    const auto bounds = policy.limitsSquared();
    policy.weights.penalty[Location] = position_weight;
    for (int rank = Speed; rank < optimization::RankCount; ++rank) {
        policy.weights.penalty[rank] = motion_weight / bounds[rank];
    }
    return policy;
}

/** @brief 按复用段真实端速对新增段双向传播速度包络，端点和拐角共同限制初值。
 * @param route 世界系已验证折线。
 * @param prefix 带时间的旧轨引导。
 * @param job 首端运动状态和目标。
 * @param settings 巡航与物理上界。
 * @return 从切换点开始的累计秒数，零长度边或非有限值由引导校验拒绝。
 */
Eigen::VectorXd travelTimes(const Route &route, const Prefix &prefix, const Request &job,
                            const Settings &settings) {
    const auto first = prefix.durations_s.size();
    const auto count = route.regions.size();
    const auto &points = route.guide_m;
    Eigen::VectorXd times = Eigen::VectorXd::Zero(count + 1);
    for (std::size_t edge = 0; edge < first; ++edge) {
        times(edge + 1) = times(edge) + prefix.durations_s[edge];
    }

    // 用可建立的加速度和局部曲率估计限速；入口速度保留真实投影，反向时增加折返时间。
    const Position incoming = first ? prefix.exit_velocity_m_s : Position(job.head.col(Speed));
    const double initial = incoming.dot((points[first + 1] - points[first]).normalized());
    const double cruise = settings.cruise_m_s;
    const double acceleration = settings.max_acceleration_m_s2;
    Eigen::VectorXd speeds = Eigen::VectorXd::Constant(count + 1, cruise);
    speeds(first) = std::max(0.0, initial);
    speeds(count) = 0.0;
    for (std::size_t edge = first; edge + 1 < count; ++edge) {
        const Position delta = points[edge + 1] - points[edge];
        const Position next = points[edge + 2] - points[edge + 1];
        const double turn = (next.normalized() - delta.normalized()).norm();
        const double span_m = std::min(delta.norm(), next.norm());
        const double available = std::min(acceleration, settings.max_jerk_m_s3 * span_m / cruise);
        if (turn > 0) {
            speeds(edge + 1) = std::min(cruise, std::sqrt(available * span_m / turn));
        }
        speeds(edge + 1) = std::min(speeds(edge + 1),
            std::sqrt(speeds(edge) * speeds(edge) + 2 * acceleration * delta.norm()));
    }

    // 从停车末端反向传播制动可达速度。保留首端边界，求解后独立复核。
    for (std::size_t edge = count; edge > first + 1; --edge) {
        const double span_m = (points[edge] - points[edge - 1]).norm();
        speeds(edge - 1) = std::min(speeds(edge - 1),
            std::sqrt(speeds(edge) * speeds(edge) + 2 * acceleration * span_m));
    }
    for (std::size_t edge = first; edge < count; ++edge) {
        const double span_m = (points[edge + 1] - points[edge]).norm();
        const double entry = speeds(edge);
        const double exit = speeds(edge + 1);
        const double peak_squared = acceleration * span_m + (entry * entry + exit * exit) / 2;
        const double peak = std::max(entry, std::min(cruise, std::sqrt(peak_squared)));
        const double flat_m = std::max(0.0, (peak_squared - peak * peak) / acceleration);
        const double turn_s = edge == first ? std::max(0.0, -initial) / acceleration : 0.0;
        times(edge + 1) = times(edge) + (2 * peak - entry - exit) / acceleration + flat_m / peak + turn_s;
    }
    return times;
}

/** @brief 将参考点闭盒转换为世界系外法向半空间，不重复膨胀机体。
 * @param region 已证实的单段安全凸域，单位米。
 * @return 后端位置约束，值持有各平面。
 */
optimization::Corridor halfSpaces(const Polytope &region) {
    const auto &box = region.bounds;
    optimization::Corridor planes;
    for (int axis = 0; axis < Position::RowsAtCompileTime; ++axis) {
        planes.push_back({Position::Unit(axis), -box.upper_m(axis)});
        planes.push_back({-Position::Unit(axis), box.lower_m(axis)});
    }
    for (const auto &cut : region.cuts) {
        planes.push_back({cut.normal, -cut.limit_m});
    }
    return planes;
}

/** @brief 将每个 Mapping 凸域绑定到一段物理时间，保留运动中非零首端导数。
 * @param route 已简化的可行折线与走廊。
 * @param job 未来切换时刻的世界系 PVAJ 及目标。
 * @param settings 在线动力学限制。
 * @param prefix 复用段及终端速度。
 * @param solve 时间尺度及求解预算。
 * @return 时长种子有效时返回硬约束问题，否则为空。
 */
std::optional<Problem> bindRoute(const Route &route, const Request &job, const Settings &settings,
                                 const Prefix &prefix, const optimization::SolveOptions &solve) {
    Problem request;
    request.head = job.head;
    request.tail.col(Location) = route.guide_m.back();
    request.policy = dynamics(settings);
    for (const auto &box : route.regions) {
        request.corridors.push_back(halfSpaces(box));
    }

    // 明确给出时间戳，避免以静止首端重估运动中的轨迹。
    optimization::GuidePath guide;
    guide.samples_m.resize(route.guide_m.size(), Position::RowsAtCompileTime);
    for (optimization::Index row = 0; row < guide.samples_m.rows(); ++row) {
        guide.samples_m.row(row) = route.guide_m[row].transpose();
        guide.knots.push_back(row);
    }
    guide.stamps_s = travelTimes(route, prefix, job, settings);
    auto seed = optimization::makeGuide(request, guide, solve.minimum_s, solve.cruise_fraction);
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
 * @param prefix 已复用的引导和走廊统计，停车段为空前缀。
 * @return 自持有的计划，发布前仅由当前线程填充备份。
 */
std::shared_ptr<Flight> bake(const Request &request, Route route, const Problem &problem, const optimization::Variables &state,
          int iterations, bool braking, const Prefix &prefix) {
    auto flight = std::make_shared<Flight>();
    flight->start_s = request.switch_s;
    flight->parent = request.parent;
    flight->generation = request.generation;
    flight->route = std::move(route);
    flight->iterations = iterations;
    flight->braking = braking;
    flight->reused_edges = static_cast<int>(prefix.regions.size());
    flight->reused_boxes = static_cast<int>(prefix.retained_indices.size());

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

/** @brief 同目标旧轨还能覆盖下一次接续时，避免为有限进展接管大幅绕行的新轨。
 * @param candidate 通过当前地图复核的新轨。
 * @param job 只读请求，旧轨与新轨共享切换状态。
 * @param settings 周期（秒）和引导段长度（米）。
 * @param carry 共享快照下的旧轨复核与剩余质量。
 * @param cost_s 新轨考虑切换成本后的等效秒数。
 * @return 有足够续航且候选未改善统一代价，或终段精修未达标时为真。
 */
bool preferActive(const Flight &candidate, const Request &job, const Settings &settings,
                  const Incumbent &carry, double cost_s) {
    if (!carry.isValid()) {
        return false;
    }
    const auto &active = job.previous;

    // 可选终段精修只接受同样到达目标、至少缩短一格且到达时间不推迟的候选。
    const double next_m = candidate.remainingLengthM(job.switch_s);
    const double active_m = carry.value.length_m;
    if (job.refine_final) {
        const double deadline_s = active->start_s + active->ends_s.back();
        return cost_s >= carry.value.cost_s || !candidate.route.final || next_m + job.sample->view->resolutionM() > active_m ||
               candidate.start_s + candidate.ends_s.back() > deadline_s;
    }

    // 尚有可执行窗口时，同道、换道都必须改善。临近停车优先获得续航。
    const double renewal_m = settings.search.edge_m +
        settings.max_speed_m_s * (settings.lead_s + settings.replan_s + handoff_guard_s);
    // 续航的价值来自延伸已证前沿，不能让短停车段在低水位接受任意大的折返。
    const double old_remaining_m = (job.goal_m - active->route.guide_m.back()).norm();
    const double new_remaining_m = (job.goal_m - candidate.route.guide_m.back()).norm();
    const double added_m = next_m - active_m;
    const double progress_m = old_remaining_m - new_remaining_m;
    const bool excessive = added_m - progress_m > settings.search.edge_m;
    if (active_m <= renewal_m && !excessive && progress_m > 0) {
        return false;
    }
    return cost_s >= carry.value.cost_s;
}

/** @brief 将一个独立凸域链绑定到七次 NUBS，初值保留旧轨的物理时间和内点。
 * @param job 本候选独占的时间截止点、冻结地图和公共首端。
 * @param settings 物理限值和软约束参数。
 * @param relaxed 仅在整池失败后按最小软余量重试，物理包络不变。
 * @param branch 已膨胀并做过时长对齐的引导。
 * @param[in,out] stages 累计求解耗时及求值次数。
 * @param[out] flight 成功后由调用方独占写入备份，失败保持空。
 * @return 仅连续硬约束和实际段末地图复核通过时为 Ready。
 */
Outcome optimizeBranch(const Request &job, const Settings &settings, bool relaxed,
                       const Branch &branch, Stages &stages, std::shared_ptr<Flight> &flight) {
    const auto timing = Clock::now();
    Branch tail = branch;
    Request boundary = job;
    const auto fixed = stages.carry_verified ? freezePrefix(job, settings, tail) : std::nullopt;
    if (fixed) {
        boundary.head = fixed->evaluateOffset(fixed->ends_s.back());
    }
    const auto &prefix = tail.prefix;
    const auto &route = tail.route;

    // 新增段根据出口状态分时，共用原作业截止时间和父序号。
    optimization::SolveOptions solve;
    solve.budget.deadline = job.deadline;
    auto &stage = solve.refinement.emplace();
    stage.pilot_steps = settings.pilot_steps;
    stage.polish_steps = settings.polish_steps;
    // 已获证的替代方案允许提前淘汰困难候选。恢复池保留完整的无解修复预算。
    if (!relaxed && (stages.feasible || stages.carry_verified)) {
        solve.budget.iterations = stages.feasible ? stage.pilot_steps * 2 : stage.polish_steps;
    }
    auto problem = bindRoute(route, boundary, settings, prefix, solve);
    stages.guide_ms += elapsedMs(timing);
    if (!problem) {
        return Outcome::SeedFailed;
    }

    // 仅软问题预留数值余量，硬验证仍采用原始物理限制。
    const auto optimize = Clock::now();
    constexpr double reserve = 0.97;
    auto soft = *problem;
    // 引导绕开了未证实格，平滑时也应尽量保留这部分余量，避免贴着体素边缘切弯。
    constexpr double minimum_soft_margin_m = 0.035;
    // 避免在紧贴已认证切面的种子上重复追求不可达的统一软余量。
    double room_m = settings.search_margin_m;
    for (std::size_t edge = 0; edge < route.regions.size(); ++edge) {
        for (const auto &plane : route.regions[edge].cuts) {
            const double extent_m = std::max(plane.normal.dot(route.guide_m[edge]),
                                             plane.normal.dot(route.guide_m[edge + 1]));
            room_m = std::min(room_m, plane.limit_m - extent_m);
        }
    }
    soft.policy.soft_margin_m = relaxed ? minimum_soft_margin_m : std::max(minimum_soft_margin_m, room_m);

    // 将一米弧长折算成巡航同等距离的时间代价。积分仅用于择优，不替代凸包硬验证。
    const double cost_per_m = soft.policy.weights.time / settings.cruise_m_s;
    soft.integrals.push_back(optimization::arcLength(cost_per_m, settings.cruise_m_s));
    soft.policy.intervals = degree;
    soft.policy.speed_m_s = std::min(reserve * settings.max_speed_m_s, settings.cruise_m_s);
    soft.policy.acceleration_m_s2 *= reserve;
    soft.policy.jerk_m_s3 *= reserve;
    const auto solution = optimization::VerifiedSolver<degree>(soft, *problem, solve).solve();
    auto &trial = stages.trials.emplace_back();
    trial.solve_ms = elapsedMs(optimize);
    trial.pieces = static_cast<int>(route.regions.size());
    trial.steps = solution.iterations;
    trial.evaluations = solution.evaluations;
    trial.first_clear = solution.first_clear;
    trial.stop = optimization::stopName(solution.stop);
    trial.source = prefix.durations_s.empty() ? "fresh" : "warm";
    if (fixed) {
        trial.source = "suffix";
    }
    if (relaxed) {
        trial.source = "recovery";
    }
    if (solution.best) {
        trial.best_step = solution.best->iteration;
    }
    stages.solve_ms += trial.solve_ms;
    stages.evaluations += solution.evaluations;
    stages.iterations += solution.iterations;
    ++stages.solves;
    if (fixed || !prefix.durations_s.empty()) {
        ++stages.warm_solves;
    }
    if (!solution.isValid()) {
        return Outcome::Infeasible;
    }

    const auto verify = Clock::now();
    auto candidate = bake(job, route, *problem, solution.best->physical,
                          solution.iterations, false, prefix);
    const bool valid = (!fixed || prepend(*fixed, *candidate)) && candidate->isValid() &&
                       candidate->review(*job.sample->view, settings, job.switch_s) == Verdict::Clear;
    stages.verify_ms += elapsedMs(verify);
    if (!valid) {
        return Outcome::Unverified;
    }
    flight = std::move(candidate);
    trial.certified = true;
    ++stages.feasible;
    return Outcome::Ready;
}

/** @brief 仅为胜出主轨准备近端停车，不让试探候选挤占制动时间。
 * @param job 公共切换状态及整个作业的绝对截止时刻。
 * @param settings 已校验的控制周期和约束。
 * @param[in,out] flight 唯一胜出的主轨，共享为只读计划前补充备份。
 * @param[in,out] result 记录交付对象与备份计时。
 */
void prepareWinner(const Request &job, const Settings &settings,
                   std::shared_ptr<Flight> flight, Result &result) {
    auto &stages = result.stages;
    // 主轨本身已有完整停车证明；额外预制近端分支，后续地图改变时仍须复核。
    const auto prepare = Clock::now();
    const double separation_s = settings.lead_s + settings.replan_s + handoff_guard_s;
    if (flight->ends_s.back() > separation_s + settings.lead_s && Clock::now() < job.deadline) {
        Request stop = job;
        stop.refine_final = false;
        stop.parent = job.parent + 1;
        stop.previous = flight;
        stop.switch_s = flight->start_s + separation_s;
        stop.reuse_until_s = flight->start_s + flight->ends_s.back();
        stop.head = flight->evaluate(stop.switch_s);
        flight->prepared = brake(stop, settings);
        if (flight->prepared) {
            stages.backup_pieces = static_cast<int>(flight->prepared->ends_s.size());
        }
    }
    stages.backup_ms = elapsedMs(prepare);
    const auto &points = flight->route.guide_m;
    for (std::size_t edge = 1; edge < points.size(); ++edge) {
        stages.guide_length_m += (points[edge] - points[edge - 1]).norm();
    }
    result.flight = std::move(flight);
}

/** @brief 一次候选池竞争的最优已证轨迹，不保存对上轮任务的引用。 */
struct Winner {
    std::shared_ptr<Flight> flight;
    Quality value;
    std::size_t trial = 0;
    double score_s = 0;
    std::size_t index = 0;

    /** @brief 检查是否已有可交付主轨。
     * @return 已验证的主轨带有有限物理指标时为真。
     */
    bool isValid() const {
        return flight && value.isValid();
    }
};

/** @brief 更新同任务的最近分叉。仅持有几何副本，旧证书不能直接用于执行。
 * @param[in,out] memory 后台作业持有的独立通道表。
 * @param route 已膨胀并完成剪枝的本轮引导。
 * @param id 正常通道身份，重连时沿用。
 * @param job 冻结地图和本次接续时刻，ROS 秒。
 * @param settings 通道容量与搜索时域。
 */
void remember(ChannelMemory &memory, const Route &route, std::uint64_t id,
              const Request &job, const Settings &settings) {
    auto &paths = memory.paths;
    paths.erase(std::remove_if(paths.begin(), paths.end(), [&](const Passage &path) {
        return path.id == id || (job.switch_s - path.seen_s) * settings.cruise_m_s > settings.search.horizon_m;
    }), paths.end());
    paths.insert(paths.begin(), Passage{id, job.switch_s, route});
    if (paths.size() > static_cast<std::size_t>(settings.channel_limit)) {
        paths.resize(settings.channel_limit);
    }
}

/** @brief 在独立截止时间内求解候选，失败时已有优胜解仍可交付。
 * @param job 含共同未来 ROS 状态和本轮可用的单调时钟期限。
 * @param settings 已校验的几何和运动参数。
 * @param carry 同一首端下的原轨复核与几何信息。
 * @param relaxed 全池失败时降低引导软余量，不改变统一的实际曲线评价。
 * @param pool 按动力学代理排序的候选，按值接收后分别膨胀。
 * @param[in,out] result 后台统计及可视化快照。
 * @return 已获证的最优候选，整池失败时不持有轨迹。
 */
Winner compete(const Request &job, const Settings &settings, const Incumbent &carry,
               bool relaxed, std::vector<Branch> pool, Result &result) {
    Winner winner;
    std::vector<Route> cache;
    auto &stages = result.stages;
    int attempts = 0;
    for (auto &branch : pool) {
        auto &view = result.channels.emplace_back();
        view.guide_m = branch.route.guide_m;
        if (attempts >= settings.solve_limit || stages.solves >= settings.job_solve_limit ||
            Clock::now() >= job.deadline) {
            continue;
        }

        // 相同搜索快照共享凸域，任一膨胀失败不影响其他分支。
        const auto build = Clock::now();
        const bool valid = inflateBranch(job, settings, branch, cache, stages);
        stages.corridor_ms += elapsedMs(build);
        if (!valid) {
            continue;
        }
        view.guide_m = branch.route.guide_m;
        view.regions = branch.route.regions;
        auto &memory = result.memory;
        const auto id = branch.passage_id ? *branch.passage_id : memory.next_id++;
        remember(memory, branch.route, id, job, settings);

        // 每轮求解只使用剩余份额，保留第二条通道和最终认证的时间。
        Request trial = job;
        const int remaining = std::min<int>(settings.solve_limit, pool.size()) - attempts;
        const auto now = Clock::now();
        if (now >= job.deadline) {
            continue;
        }
        trial.deadline = now + (job.deadline - now) / remaining;
        ++attempts;
        std::shared_ptr<Flight> flight;
        const auto outcome = optimizeBranch(trial, settings, relaxed, branch, stages, flight);
        if (!flight) {
            if (!winner.flight) {
                result.outcome = outcome;
            }
            continue;
        }

        // 统一比较实际曲线的剩余任务代价，不比较各自的正则化目标。
        const auto compare = Clock::now();
        const auto value = quality(*flight, job, settings);
        if (!value.isValid()) {
            result.outcome = Outcome::Unverified;
            stages.selection_ms += elapsedMs(compare);
            continue;
        }
        view.cost_s = value.cost_s;
        view.curve_m = remainingPath(*flight, job.switch_s);
        const double score_s = value.cost_s + switchCost(*flight, job, settings, carry, view);
        const bool inherit = !carry.path_m.empty() && !view.switches;
        flight->channel_id = inherit ? job.previous->channel_id : id;
        if (inherit && id != flight->channel_id) {
            memory.paths.erase(memory.paths.begin());
            remember(memory, branch.route, flight->channel_id, job, settings);
        }
        // 每个候选先通过旧轨门槛，避免被否决的第一名遮挡可交付的第二名。
        if (!preferActive(*flight, job, settings, carry, score_s) &&
            (!winner.flight || score_s < winner.score_s)) {
            winner = {std::move(flight), value, stages.trials.size() - 1, score_s, result.channels.size() - 1};
            stages.reused_m = 0;
            const auto &guide = winner.flight->route.guide_m;
            for (int edge = 0; edge < winner.flight->reused_edges; ++edge) {
                stages.reused_m += (guide[edge + 1] - guide[edge]).norm();
            }
        }
        stages.selection_ms += elapsedMs(compare);
    }
    return winner;
}

}  // namespace

Result plan(const Request &job, const Settings &settings) {
    if (!job.isValid() || !settings.isValid()) {
        return {};
    }
    const auto start = Clock::now();
    Result result;
    result.memory = job.memory;
    result.memory.generation = job.generation;
    if (job.previous) {
        result.memory.next_id = std::max(result.memory.next_id, job.previous->channel_id + 1);
    }
    if (start >= job.deadline) {
        result.outcome = Outcome::Late;
        return result;
    }
    result.outcome = Outcome::SearchFailed;
    const Query query{static_cast<std::uint64_t>(std::ceil(job.switch_s * ns_per_s)),
                      static_cast<std::uint64_t>(settings.evidence_s * ns_per_s), settings.half_extent_m};
    const auto carry = inspectActive(job, settings);
    result.stages.carry_verified = carry.isValid();
    const Prefix prefix = continuation(job, settings, query);
    result.stages.reuse_ms = elapsedMs(start);

    // 搜索最多占三分之一，预留一个控制周期给胜出轨迹的停车准备及返回。
    constexpr int search_divisor = 3;
    Request discovery = job;
    discovery.deadline = start + (job.deadline - start) / search_divisor;
    Request work = job;
    const auto guard = std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(control_period_s));
    work.deadline -= std::min(guard, (job.deadline - start) / search_divisor);
    auto pool = branches(discovery, settings, prefix, result.stages);
    if (result.stages.explored) {
        result.memory.explored_s = job.switch_s;
    }
    auto winner = compete(work, settings, carry, false, std::move(pool), result);

    // 全池无证时放弃旧引导，恢复原冷启动的最小软余量。真实包络和运动硬限不变。
    if (!winner.flight && !result.stages.feasible &&
        result.stages.solves < settings.job_solve_limit && !job.refine_final && Clock::now() < work.deadline &&
        (!prefix.regions.empty() || settings.search_margin_m > 0)) {
        Prefix cold;
        cold.points_m.push_back(job.head.col(Location));
        auto retry = settings;
        retry.channel_limit = 1;
        retry.solve_limit = 1;

        // 先保持带余量的几何种子，只松弛软代价；同时保留真实包络下的独立通道。
        // 两路都按原始包络和同一余量偏好比较，避免冷启动自动得到额外净空奖励。
        Request restart = work;
        restart.memory = {};
        auto fresh = branches(restart, retry, cold, result.stages);
        if (settings.search_margin_m > 0 && Clock::now() < work.deadline) {
            retry.search_margin_m = 0;
            auto tight = branches(restart, retry, cold, result.stages);
            if (!tight.empty() && (fresh.empty() || tight.front().route.guide_m != fresh.front().route.guide_m)) {
                fresh.push_back(std::move(tight.front()));
            } else if (!tight.empty()) {
                --result.stages.candidates;
            }
        }
        winner = compete(restart, settings, carry, true, std::move(fresh), result);
    }

    // 最后才允许替换执行轨，候选间比较不影响控制器已有的停车分支。
    if (winner.isValid()) {
        result.stages.trials[winner.trial].selected = true;
        result.channels[winner.index].selected = true;
        prepareWinner(job, settings, std::move(winner.flight), result);
        result.outcome = Outcome::Ready;
    } else if (carry.isValid()) {
        result.stages.kept_after_failure = result.stages.feasible == 0;
        result.outcome = Outcome::KeptActive;
    }
    if (Clock::now() >= job.deadline) {
        result.flight.reset();
        result.outcome = Outcome::Late;
    }
    result.elapsed_ms = elapsedMs(start);
    return result;
}

namespace {
/** @brief 校验一个解析停车终点，真实运动学约束与连续扫掠必须同时成立。
 * @param job 切换状态与冻结地图。
 * @param settings 机体与证据预算。
 * @param stop 期望静止位置，世界系米。
 * @param via 可选半程时间点位置（米），用于在弯道内分两段减速。
 * @param span_s 减速持续时间，秒。
 * @return 经整段连续复核的停车分支，不可行时为空。
 */
Plan stoppingLeg(const Request &job, const Settings &settings, const Position &stop,
                 const std::optional<Position> &via, double span_s) {
    const auto &map = *job.sample->view;
    const Position start = job.head.col(Location);
    // 停车分支没有前端走廊。这里只限制地图定义域，实际包络由下方连续扫掠认证，
    // 避免要求斜向制动的整个轴对齐大盒都为空闲。
    const Polytope domain{map.bounds(), {}};
    // 保持首端加速度与 jerk，任意候选终点都由七次夹持边界重新生成。
    Problem request;
    request.head = job.head;
    request.tail.col(Location) = stop;
    request.policy = dynamics(settings);
    const int pieces = via ? 2 : 1;
    request.guide.points_m.resize(pieces - 1, Position::RowsAtCompileTime);
    Path guide{start};
    if (via) {
        request.guide.points_m.row(0) = via->transpose();
        guide.push_back(*via);
    }
    guide.push_back(stop);
    request.guide.durations_s = Eigen::VectorXd::Constant(pieces, span_s / pieces);
    request.corridors.assign(pieces, halfSpaces(domain));
    Problem::Curve curve;
    curve.generate(request.guide.points_m, request.head, request.tail, request.guide.durations_s);
    const int depth = optimization::SolveOptions{}.verification_depth;
    if (optimization::verify(request, curve.normalizedCoefficients(), request.guide.durations_s,
                             depth) != optimization::Check::Clear) {
        return {};
    }
    Route route{guide, guide, std::vector<Polytope>(pieces, domain)};
    const auto flight = bake(job, std::move(route), request, request.guide, 0, true, {});
    if (!flight->isValid() || flight->review(map, settings, job.switch_s) != Verdict::Clear) {
        return {};
    }
    return flight;
}

/** @brief 在名义停车点周围探索两级轴向偏移，仅用于常规分支不可行的当前分离时刻。
 * @param job 当前 PVAJ 和冻结地图。
 * @param settings 静态仿真限值。
 * @param center 世界系匀减速停车点（米）。
 * @param span_s 正的停车时长（秒）。
 * @return 首个连续可行的单段停车轨，所有端点失败则为空。
 */
Plan probeOffsets(const Request &job, const Settings &settings, const Position &center, double span_s) {
    // 探索范围同时限制在一格和一个机体直径内。仅移动终点，保持首端全部导数。
    const double step_m = std::min(job.sample->view->resolutionM(), settings.half_extent_m * 2);
    for (int axis = 0; axis < Position::RowsAtCompileTime; ++axis) {
        for (const double scale : {0.5, -0.5, 1.0, -1.0}) {
            const Position stop = center + (step_m * scale) * Position::Unit(axis);
            if (auto flight = stoppingLeg(job, settings, stop, std::nullopt, span_s)) {
                return flight;
            }
        }
    }
    return {};
}
}  // namespace

Plan brake(const Request &job, const Settings &settings) {
    if (!job.isValid() || !settings.isValid()) {
        return {};
    }

    // 初始下限来自速度改变量与加速度上限。搜索到两倍额定制动时间加建立和释放加速度的时间。
    const double speed_m_s = job.head.col(Speed).norm();
    const double acceleration = settings.max_acceleration_m_s2;
    const double jerk = settings.max_jerk_m_s3;
    // 按控制时钟细分停车时间，避免粗枚举跳过窄通道内的可行停车点。
    constexpr double samples_per_span = 24.0;
    const double step_s = std::max(control_period_s, settings.max_speed_m_s / acceleration / samples_per_span);
    const double first_s = std::max(settings.lead_s, speed_m_s / acceleration);
    const double last_s = 2 * (settings.max_speed_m_s / acceleration + acceleration / jerk) + step_s;
    const double horizon_s = std::min(last_s, settings.evidence_s);
    for (double span_s = first_s; span_s <= horizon_s; span_s += step_s) {
        // 对称两段七次曲线在半时刻取 13/32 vT，较五次速度积分的 27/64 vT
        // 降低中点加速度峰值，代价是增大两侧 jerk。仅作候选，所有导数独立硬检。
        constexpr double middle_ratio = 13.0 / 32;
        const double projected_s = job.switch_s + span_s / 2;
        if (job.previous && job.reuse_until_s && projected_s <= *job.reuse_until_s) {
            const Position via = job.previous->evaluate(job.switch_s + span_s * middle_ratio).col(Location);
            const Position curved = job.previous->evaluate(projected_s).col(Location);
            if (auto flight = stoppingLeg(job, settings, curved, via, span_s)) {
                return flight;
            }
        }

        // 直线候选保留首端加速度和 jerk 的 Hermite 积分修正。所有分支均按真实曲线复核。
        const Position stop = job.head.col(Location) + span_s * (job.head.col(Speed) / 2.0 +
            span_s * (job.head.col(Acceleration) / 10.0 + span_s * job.head.col(Jerk) / 120.0));
        // 初始 a、j 非零时，半程使用 Hermite 积分的对应修正系数。
        constexpr double acceleration_factor = 47.0 / 640;
        constexpr double jerk_factor = 7.0 / 1280;
        const Position via = job.head.col(Location) + span_s * (middle_ratio * job.head.col(Speed) +
            span_s * (acceleration_factor * job.head.col(Acceleration) +
                      span_s * jerk_factor * job.head.col(Jerk)));
        if (auto flight = stoppingLeg(job, settings, stop, via, span_s)) {
            return flight;
        }
        if (auto flight = stoppingLeg(job, settings, stop, std::nullopt, span_s)) {
            return flight;
        }
    }
    return {};
}

Plan offsetBrake(const Request &job, const Settings &settings) {
    if (!job.isValid() || !settings.isValid()) {
        return {};
    }
    const auto &map = *job.sample->view;
    const Query query{static_cast<std::uint64_t>(std::ceil(job.switch_s * ns_per_s)),
                      static_cast<std::uint64_t>(settings.evidence_s * ns_per_s), settings.half_extent_m};
    const Position start = job.head.col(Location);
    if (map.checkSegment(start, start, query) != Verdict::Clear) {
        return {};
    }

    // 以速度变化和加速度建立时间估算停车时域。仅在最后一个分离时刻执行，限制枚举量。
    const double deceleration_s = job.head.col(Speed).norm() / settings.max_acceleration_m_s2;
    const double ramp_s = settings.max_acceleration_m_s2 / settings.max_jerk_m_s3;
    const double first_s = std::max(settings.lead_s, deceleration_s);
    const double last_s = std::min(settings.evidence_s, 2 * (first_s + ramp_s));
    if (last_s <= first_s) {
        return {};
    }
    constexpr int intervals = 12;
    for (int index = 1; index <= intervals; ++index) {
        const double span_s = first_s + (last_s - first_s) * index / intervals;
        const Position center = start + job.head.col(Speed) * (span_s / 2);

        if (auto flight = probeOffsets(job, settings, center, span_s)) {
            return flight;
        }
    }
    return {};
}

}  // namespace motion_planner::navigation
