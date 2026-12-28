#include "certification/schedule.hpp"
#include "curvature/inverse.hpp"
#include <DiffCorridorAtlas.hpp>
#include <iostream>
#include <cstdlib>

namespace forest {
namespace {
namespace dc = DiffCorridor;
namespace atlas = dc::atlas;

/** @brief 构造一条实际穿越两个单元的合成路径，以独立 Atlas 核对约束语义。
 * @param workspace 世界系外盒（米）。
 * @param route 两个相邻的轴对齐闭盒和引导线。
 * @return 已审计的场，连通性或阻塞测试不符合预期时抛异常。
 */
Field fixture(const nav::Box &workspace, const nav::Route &route) {
    const atlas::Domain domain{atlas::Polytope::box({workspace.lower_m, workspace.upper_m})};
    std::vector<atlas::Polytope> cells;
    for (const auto &region : route.regions) {
        cells.push_back(atlas::Polytope::box({region.bounds.lower_m, region.bounds.upper_m}));
    }
    const auto clear = dc::ObstacleMap::fromPoints({});
    const auto blocked = dc::ObstacleMap::fromPoints({nav::Position::Zero()});
    if (!clear || !blocked || atlas::Atlas::fromCover(domain, *blocked, cells)) {
        throw std::runtime_error("obstacle audit failed");
    }

    // 单独测试跨域连接，确认安全输入未被拒绝。
    const auto space = atlas::Atlas::fromCover(domain, *clear, cells);
    if (!space) {
        throw std::runtime_error("cover rejected");
    }
    const auto paths = space->topK(route.guide_m.front(), route.guide_m.back(), 0, 1);
    if (!paths || paths->empty()) {
        throw std::runtime_error("missing channel");
    }
    auto channel = space->corridor(paths->front(), *clear);
    if (!channel) {
        throw std::runtime_error("assembly failed");
    }
    return std::make_shared<const dc::Corridor>(std::move(*channel));
}

/** @brief 单独在激活位置损失上检查内点和每段时长的完整伴随梯度。
 * @param problem 静止边界、两段米制问题。
 * @param field 已审计的测试场。
 * @param mode 积分绑定或全局场。
 */
void checkGradient(const Problem &problem, const Field &field, Mode mode) {
    opt::Breakdown report;
    auto soft = soften(problem, mode, field, report);
    soft.policy.weights = {};
    soft.policy.weights.penalty.fill(0);
    soft.policy.weights.time = 0;
    soft.policy.weights.energy = 0;
    soft.policy.weights.attraction = 0;
    soft.policy.weights.time_ratio = 0;
    opt::Objective<degree> objective(soft);

    // 位于侧壁外的试探激活罚项，非对称时长避免对称抵消。
    auto state = problem.guide;
    state.points_m.row(0) = nav::Position(0.1, 1.15, 0.05).transpose();
    state.durations_s(0) *= 1.2;
    Problem::Curve::Gradient gradient;
    const auto terms = objective.evaluate(state, gradient);
    if (!(terms.integral > 0 && terms.total() == terms.integral)) {
        throw std::runtime_error("inactive differential");
    }
    opt::Decision physical;
    opt::Decision exact;
    opt::pack(state.durations_s, state.points_m, physical);
    opt::pack(gradient.durations, gradient.points, exact);

    // 中心差分覆盖每个自由变量，包含物理时间测度对段时长的导数。
    const auto cost = [&](const opt::Decision &point) {
        opt::Variables trial;
        opt::unpack(point, state.durations_s.size(), trial);
        return objective.evaluate(trial, gradient).total();
    };
    constexpr double delta = 1e-5;
    constexpr double tolerance = 1e-4;
    for (opt::Index axis = 0; axis < physical.size(); ++axis) {
        const opt::Decision step = delta * opt::Decision::Unit(physical.size(), axis);
        const double numeric = (cost(physical + step) - cost(physical - step)) / (2 * delta);
        if (!(std::abs(numeric - exact(axis)) <= tolerance * std::max(1.0, std::abs(numeric)))) {
            throw std::runtime_error("gradient mismatch");
        }
    }
}

/** @brief 以局部损失梯度差分核对全场解析 Hessian，要求圆角真实激活曲率项。
 * @param problem 两段米制硬问题。
 * @param field 单元棱角相交的只读场。
 */
void checkHessian(const Problem &problem, const Field &field) {
    opt::Breakdown extra;
    auto soft = soften(problem, Mode::Field, field, extra);
    auto loss = soft.policy;
    loss.weights = problem.policy.weights;
    const auto gradient = [&](const opt::Vector &point_m) {
        opt::Sample sample;
        sample.state[opt::Position] = point_m;
        return soft.integrals.front()(sample).state[opt::Position];
    };

    // 立方体两外面等高，沿棱角横向的梯度变化来自场本身，不能被纯外积替代。
    const opt::Vector corner_m(-1, 1.05, 1.05);
    constexpr double delta_m = 1e-6;
    constexpr double relative_tolerance = 1e-4;
    const auto exact = spatialCurvature(field, corner_m, loss, Metric::Analytic);
    const auto outer = spatialCurvature(field, corner_m, loss, Metric::Outer);
    Eigen::Matrix3d numeric;
    for (int axis = 0; axis < opt::Vector::RowsAtCompileTime; ++axis) {
        const opt::Vector step_m = delta_m * opt::Vector::Unit(axis);
        numeric.col(axis) = (gradient(corner_m + step_m) - gradient(corner_m - step_m)) / (2 * delta_m);
    }
    if (!exact.isApprox(numeric, relative_tolerance) || exact.isApprox(outer, relative_tolerance)) {
        throw std::runtime_error("field Hessian mismatch");
    }
}

/** @brief 检查延迟补证和移动球命中，不允许跨界大步沿用旧证书。
 * @param problem 两段测试曲线，世界系米制。
 * @param field 本轮只读场。
 */
void checkSchedule(const Problem &problem, const Field &field) {
    const opt::SolveOptions options;
    const opt::Coordinates shared(problem, options.minimum_s, options.scales);
    const auto eager = solve(problem, shared, Mode::Field, field);
    const auto lazy = solve(problem, shared, Mode::Field, field, {ProofMode::Reuse, true});
    if (!eager.isValid() || !lazy.isValid() || !lazy.proof.deferred ||
        eager.solution.best->physical.durations_s != lazy.solution.best->physical.durations_s ||
        eager.solution.best->physical.points_m != lazy.solution.best->physical.points_m) {
        throw std::runtime_error("delayed proof changed solution");
    }

    // 用慢速轨迹隔离动力学因素，轻微改动后应能复用，再将内点移出侧壁。
    Trial trial;
    Schedule schedule(problem, field, {ProofMode::Reuse, false}, 0, trial);
    auto state = problem.guide;
    state.durations_s.setConstant(4);
    Problem::Curve curve;
    const auto inspect = [&]() {
        curve.generate(state.points_m, problem.head, problem.tail, state.durations_s);
        schedule.accept({}, state, {}, curve);
    };
    inspect();
    state.points_m.row(0).y() += 1e-6;
    inspect();
    state.points_m.row(0).y() = 2;
    inspect();
    if (trial.proof.reused == 0 || trial.field_checks != 3 || trial.field_passes != 2) {
        throw std::runtime_error("certificate drift mismatch");
    }
}

/** @brief 对照原 VerifiedSolver 并验证单段跨域、缺证拒绝和等段数初值。
 * @param route 含两条弦的世界系测试引导。
 * @param workspace 各轴完整覆盖路径的闭盒。
 * @param field 合成几何场。
 */
void checkSolves(const nav::Route &route, const nav::Box &workspace, const Field &field) {
    const auto bound = prepare(route, workspace, Mode::Hull);
    const auto unbound_problem = prepare(route, workspace, Mode::Field);
    const auto compact = prepare(route, workspace, Mode::Compact);
    if (bound.guide.points_m != unbound_problem.guide.points_m || bound.guide.durations_s != unbound_problem.guide.durations_s
        || compact.guide.durations_s.size() != 1 || compact.guide.durations_s.sum() != bound.guide.durations_s.sum()) {
        throw std::runtime_error("seed mismatch");
    }
    checkHessian(unbound_problem, field);
    checkSchedule(unbound_problem, field);
    checkGradient(bound, field, Mode::Sample);
    checkGradient(unbound_problem, field, Mode::Field);

    // 与现有默认后端逐项比对，防止脱离基线的停止规则悄悄改变。
    const opt::SolveOptions options;
    const opt::Coordinates shared(bound, options.minimum_s, options.scales);
    opt::Breakdown report;
    const auto soft = soften(bound, Mode::Hull, {}, report);
    const auto reference = opt::VerifiedSolver<degree>(soft, bound, options).solve();
    const auto trial = solve(bound, shared, Mode::Hull, {});
    if (!trial.isValid() || !reference.isValid() || reference.stop != trial.solution.stop
        || reference.evaluations != trial.solution.evaluations
        || reference.best->physical.durations_s != trial.solution.best->physical.durations_s
        || reference.best->physical.points_m != trial.solution.best->physical.points_m) {
        throw std::runtime_error("baseline mismatch");
    }

    // 两端分别只在一个单元中，整段须通过全局认证。故意移出末端应无已证候选。
    const opt::Coordinates reduced(compact, options.minimum_s, options.scales);
    const auto crossing = solve(compact, reduced, Mode::Compact, field);
    auto invalid = compact;
    invalid.tail.col(opt::Position) += nav::Position::UnitX();
    const auto rejected = solve(invalid, reduced, Mode::Compact, field);
    if (!crossing.isValid() || !crossing.field_passes || rejected.isValid() || !rejected.field_checks) {
        throw std::runtime_error("continuous proof mismatch");
    }
}
}
}

/** @brief 无需 ROS 和外部录包的合成回归。
 * @return 所有检查通过返回零，异常时输出诊断并返回非零。
 */
int main() {
    using namespace forest;
    try {
        const nav::Box workspace{nav::Position::Constant(-5), nav::Position::Constant(5)};
        nav::Route route;
        route.guide_m = {{-2, 0, 0}, {0, 0, 0}, {2, 0, 0}};
        route.raw_m = route.guide_m;
        route.regions = {{{{-2.5, -1, -1}, {0.5, 1, 1}}, {}},
                         {{{-0.5, -1, -1}, {2.5, 1, 1}}, {}}};
        checkSolves(route, workspace, fixture(workspace, route));
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
