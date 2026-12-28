#include "core/solve.hpp"
#include "planning/flight.hpp"
#include <DiffCorridor.hpp>

namespace forest {
namespace dc = DiffCorridor;
namespace {

/** @brief 对全局场施加与平面相同的光滑单边罚，返回未乘时间权的导数。
 * @param field 不可变全局场。
 * @param point_m 世界系位置（米）。
 * @param policy 收紧后的物理策略。
 * @param[in,out] hint 仅供本次串行求解复用的查询提示。
 * @param[in,out] report 记录当前试探的位置峰值供稳定退出判据使用。
 * @return 代价密度与空间导数，查询出错拒绝试探。
 */
opt::Differential fieldLoss(const dc::Corridor &field, const nav::Position &point_m,
                           const opt::Policy &policy, dc::QueryHint &hint, opt::Breakdown &report) {
    const auto result = field.queryAbove(point_m, -policy.soft_margin_m, hint);
    if (!result.ok()) {
        throw std::runtime_error("invalid field evaluation");
    }
    if (result.hasUpperBoundCertificate()) {
        return {};
    }

    // 以标量场值为局部一维坐标，复用后端损失，按链式法则传回真实场梯度。
    opt::Differential loss;
    opt::Vector derivative = opt::Vector::Zero();
    const opt::Plane scalar{opt::Vector::UnitX(), result.sample.value_m};
    loss.cost = opt::penalize(policy, opt::Position, scalar, opt::Vector::Zero(), report, derivative, 1.0);
    loss.state[opt::Position] = derivative.x() * result.sample.gradient;
    return loss;
}

}

Problem soften(const Problem &hard, Mode mode, const Field &field, opt::Breakdown &report) {
    constexpr double reserve = 0.97;
    Problem soft = hard;
    auto &policy = soft.policy;
    policy.soft_margin_m = 0.035;
    policy.speed_m_s = std::min(policy.speed_m_s * reserve, nav::Settings{}.cruise_m_s);
    policy.acceleration_m_s2 *= reserve;
    policy.jerk_m_s3 *= reserve;
    if (mode == Mode::Hull) {
        return soft;
    }

    // 两个积分分支都让 Objective 统一处理求积测度、时间偏导与 NUBS 伴随。
    const auto loss = policy;
    policy.weights.penalty[opt::Position] = 0;
    if (mode == Mode::Sample) {
        soft.integrals.emplace_back([&hard, &report, loss](const opt::Sample &point) {
            opt::Differential result;
            for (const auto &plane : hard.corridors.at(point.piece)) {
                result.cost += opt::penalize(loss, opt::Position, plane, point.state[opt::Position],
                                             report, result.state[opt::Position], 1.0);
            }
            return result;
        });
    } else if (field) {
        soft.integrals.emplace_back([field, &report, loss, hint = dc::QueryHint{}]
                                    (const opt::Sample &point) mutable {
            return fieldLoss(*field, point.state[opt::Position], loss, hint, report);
        });
    } else {
        throw std::invalid_argument("missing field");
    }
    return soft;
}

namespace {
/** @brief 将归一化升幂系数提取为 Bézier 控制点，对每一整段证场与几何覆盖。
 * @param field 全局场，所有曲线段共用。
 * @param curve 刚完成评价的七次 NUBS 曲线。
 * @param depth 每段最大二分深度。
 * @return 仅当所有段均获连续证书时为真，未决也拒绝。
 */
bool certified(const dc::Corridor &field, const Problem::Curve &curve, int depth) {
    const opt::Operators extraction(degree, opt::Position, 0);
    dc::ProofOptions options;
    options.max_subdivision_depth = depth;
    for (const auto &block : curve.normalizedCoefficients()) {
        const opt::Points polygon = extraction.tree.front() * block;
        std::vector<dc::Vec3> controls;
        for (const auto &row : polygon.rowwise()) {
            controls.emplace_back(row.transpose());
        }
        const auto proof = dc::certifyBezier(field, controls, options);
        if (!proof || !proof.field_certified || !proof.polytope_certified) {
            return false;
        }
    }
    return true;
}
}

Trial solve(const Problem &problem, const opt::Coordinates &coordinates, Mode mode, const Field &field) {
    const auto start = nav::Clock::now();
    Trial result;
    auto &record = result.solution;
    const opt::SolveOptions options;
    opt::Breakdown extra;
    opt::Breakdown terms;
    opt::Variables state;
    Problem::Curve::Gradient gradient;
    opt::Objective<degree> objective(soften(problem, mode, field, extra));

    // 每次评价重置积分峰值，保留与当前试探一致的系数及物理梯度。
    const auto evaluate = [&](const opt::Decision &physical, opt::Decision &out) {
        opt::unpack(physical, problem.guide.durations_s.size(), state);
        extra = {};
        terms = objective.evaluate(state, gradient);
        if (mode != Mode::Hull) {
            terms.peak_excess[opt::Position] = extra.peak_excess[opt::Position];
        }
        opt::pack(gradient.durations, gradient.points, out);
        return terms.total();
    };

    // 复现 VerifiedSolver 的默认接受步逻辑，解绑组在相同硬限之外还必须通过场认证。
    opt::StabilityWindow window(options.stability);
    using Milliseconds = std::chrono::duration<double, std::milli>;
    const bool requires_field = mode == Mode::Field || mode == Mode::Compact;
    const auto accept = [&](const opt::Solution &step) -> std::optional<opt::Stop> {
        const auto begin = nav::Clock::now();
        ++record.checks;
        const auto &curve = objective.curve();
        const int depth = options.verification_depth;
        const auto check = opt::verify(problem, curve.normalizedCoefficients(), state.durations_s, depth);
        bool clear = check == opt::Check::Clear;
        if (clear && requires_field) {
            ++result.field_checks;
            clear = certified(*field, curve, depth);
            result.field_passes += static_cast<int>(clear);
        }
        result.verify_ms += Milliseconds(nav::Clock::now() - begin).count();
        if (clear && (!record.best || terms.total() < record.best->terms.total())) {
            record.best = opt::Candidate{state, terms, step.iterations, step.iterations == 0};
        }
        if (window.append(step, state, terms, problem.policy, clear)) {
            return opt::Stop::Stable;
        }
        return std::nullopt;
    };

    // 相同求值上限和线搜索，报告实际用量，所有接受点含种子均参与选优。
    const auto initial = coordinates.encode(problem.guide);
    const auto solution = opt::minimize(coordinates, initial, options.budget, evaluate, accept);
    record.stop = solution.stop;
    record.iterations = solution.iterations;
    record.evaluations = solution.evaluations;
    result.solve_ms = Milliseconds(nav::Clock::now() - start).count();
    return result;
}
}
