#include "planning/boundary.hpp"

namespace motion_planner::navigation {
namespace {
/** @brief 校验一个解析停车终点，真实运动学约束与连续扫掠必须同时成立。
 * @param job 切换状态与冻结地图。
 * @param settings 机体与证据预算。
 * @param stop 期望静止位置，世界系米。
 * @param via 可选半程时间点位置（米），用于在弯道内分两段减速。
 * @param span_s 减速持续时间，秒。
 * @return 经整段连续复核的停车分支，不可行时为空。
 */
std::shared_ptr<Flight> stoppingLeg(const Request &job, const Settings &settings, const Position &stop,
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
    const auto flight = bake(job, std::move(route), curve, request.guide, 0, true, {});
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
        if (settings.search.cancelled()) {
            return {};
        }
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

Plan prepareStop(const Request &job, const Settings &settings) {
    if (!job.previous || !job.isValid() || !settings.isValid()) {
        return {};
    }
    const auto fallback = brake(job, settings);
    const auto &parent = *job.previous;
    const double begin_s = job.switch_s - parent.start_s;
    const auto next = std::upper_bound(parent.ends_s.begin(), parent.ends_s.end(), begin_s);
    if (next == parent.ends_s.end() || Clock::now() >= job.deadline) {
        return fallback;
    }

    // 只在当前光滑段内移动分离点。失败不丢弃已认证的解析停车。
    const auto &map = *job.sample->view;
    const double width_s = std::min(settings.replan_s, *next - begin_s - control_period_s);
    const Fork fork{job.previous, begin_s, width_s, map.resolutionM()};
    if (!fork.isValid()) {
        return fallback;
    }
    Problem problem;
    problem.policy = dynamics(settings);
    problem.guide.boundary = Eigen::VectorXd::Zero(Fork::Count);
    problem.head = parent.evaluateOffset(fork.offset(problem.guide.boundary));
    const Position velocity = problem.head.col(Speed);
    const double speed = velocity.norm();
    if (speed < settings.tolerance_m_s) {
        return fallback;
    }

    // 单段零初加速度时的速度五次平滑阶跃峰值，非零初值仍由硬约束复核。
    const double accel_s = 15 * speed / (8 * settings.max_acceleration_m_s2);
    const double jerk_s = std::sqrt(10 * speed / (std::sqrt(3.0) * settings.max_jerk_m_s3));
    const double span_s = std::max({settings.lead_s, accel_s, jerk_s});
    const Position from = problem.head.col(Location);
    const Position stop = from + span_s * (velocity / 2 + span_s * problem.head.col(Acceleration) / 10
        + span_s * span_s * problem.head.col(Jerk) / 120);
    const Query query{static_cast<std::uint64_t>(std::ceil((job.switch_s + width_s + span_s) * ns_per_s)),
                      static_cast<std::uint64_t>(settings.evidence_s * ns_per_s), settings.half_extent_m};
    const auto region = map.inflatePolytope(from, stop, settings.search.expansion_m, query,
                                            settings.search.ciri_iterations);
    if (!region || Clock::now() >= job.deadline) {
        return fallback;
    }

    // 在冻结走廊中联合求时长、分离时刻及停点。只保留通过实际使用时刻扫掠的解。
    problem.corridors.push_back(halfSpaces(*region));
    problem.tail.col(Location) = stop;
    problem.guide.durations_s = Eigen::VectorXd::Constant(1, span_s);
    problem.boundary = fork;
    optimization::SolveOptions options;
    options.budget.deadline = job.deadline;
    options.budget.cancellation = settings.search.cancellation;
    options.budget.iterations = settings.pilot_steps;
    const auto solution = optimization::VerifiedSolver<degree>(problem, problem, options).solve();
    if (!solution.isValid()) {
        return fallback;
    }
    const auto &state = solution.best->physical;
    Request selected = job;
    selected.switch_s = parent.start_s + fork.offset(state.boundary);
    selected.head = parent.evaluate(selected.switch_s);
    const Position endpoint = problem.resolve(state).value.tail.col(Location);
    // 大绝对时间相加会舍入，必须在实际提交时刻重新取 PVAJ 并独立构造和验证。
    auto flight = stoppingLeg(selected, settings, endpoint, std::nullopt, state.durations_s.sum());
    if (!flight) {
        return fallback;
    }
    flight->optimized_stop = true;
    flight->iterations = solution.iterations;
    return flight;
}

}  // namespace motion_planner::navigation
