#include "curvature/inverse.hpp"
#include "curvature/trust.hpp"
#include "certification/schedule.hpp"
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

Problem soften(const Problem &hard, Mode mode, const Field &field, opt::Breakdown &report,
               ActiveSet *active) {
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
        soft.integrals.emplace_back([field, &report, loss, active, hint = dc::QueryHint{}]
                                    (const opt::Sample &point) mutable {
            const double previous = report.peak_excess[opt::Position];
            const auto term = fieldLoss(*field, point.state[opt::Position], loss, hint, report);
            if (active && report.peak_excess[opt::Position] > previous) {
                active->deepest = point;
            }
            if (active && active->multi) {
                active->observe(point, term.cost);
            }
            return term;
        });
    } else {
        throw std::invalid_argument("missing field");
    }
    return soft;
}

Trial solve(const Problem &problem, const opt::Coordinates &coordinates, Mode mode, const Field &field,
            Strategy strategy, const std::optional<opt::Variables> &initial_state) {
    if (!strategy.isValid()) {
        throw std::invalid_argument("invalid strategy");
    }
    const auto start = nav::Clock::now();
    Trial result;
    auto &record = result.solution;
    opt::SolveOptions options;
    options.budget.evaluations = strategy.evaluations;
    opt::Breakdown extra;
    opt::Breakdown terms;
    opt::Variables state;
    Problem::Curve::Gradient gradient;
    ActiveSet active;
    active.multi = strategy.metric == Metric::Woodbury;
    const auto soft = soften(problem, mode, field, extra, &active);
    opt::Objective<degree> objective(soft);
    const bool requires_field = mode == Mode::Field || mode == Mode::Compact;
    Schedule schedule(problem, requires_field ? field : Field{}, strategy, soft.policy.soft_margin_m, result);

    // 每次评价重置积分峰值，保留与当前试探一致的系数及物理梯度。
    const auto evaluate = [&](const opt::Decision &physical, opt::Decision &out) {
        opt::unpack(physical, problem.guide.durations_s.size(), state);
        extra = {};
        active.reset();
        terms = objective.evaluate(state, gradient);
        if (mode != Mode::Hull) {
            terms.peak_excess[opt::Position] = extra.peak_excess[opt::Position];
        }
        opt::pack(gradient.durations, gradient.points, out);
        return terms.total();
    };

    // 连续稳定判据与延迟历史共用同一个接受流。
    using Milliseconds = std::chrono::duration<double, std::milli>;
    const auto accept = [&](const opt::Solution &step) {
        const auto stop = schedule.accept(step, state, terms, objective.curve());
        return strategy.stable_exit ? stop : std::nullopt;
    };

    // 正交选择时空耦合与场曲率策略，标量对照不构造成对逆算子。
    std::optional<FieldInverse> metric;
    opt::InitialInverse inverse;
    if (strategy.metric != Metric::Scalar) {
        metric.emplace(problem, soft.policy, coordinates, field, strategy.metric, result);
        inverse = [&](const opt::Solution &step, const opt::Decision &input) {
            const auto begin = nav::Clock::now();
            auto direction = metric->apply(objective.curve(), state, active, step, input);
            result.curvature.elapsed_ms += Milliseconds(nav::Clock::now() - begin).count();
            return direction;
        };
    }

    // 统一预算及初值，信赖域分支仅替换步长与接受策略。
    const auto initial = coordinates.encode(initial_state ? *initial_state : problem.guide);
    const auto solution = strategy.trust
        ? trustMinimize(coordinates, initial, options.budget, evaluate, accept, inverse, result.trust)
        : opt::minimize(coordinates, initial, options.budget, evaluate, accept, inverse);
    schedule.finish();
    record.stop = solution.stop;
    record.iterations = solution.iterations;
    record.evaluations = solution.evaluations;
    result.solve_ms = Milliseconds(nav::Clock::now() - start).count();
    return result;
}
}
