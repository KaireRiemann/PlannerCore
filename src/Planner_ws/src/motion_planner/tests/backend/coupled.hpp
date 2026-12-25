#pragma once

#include "cases.hpp"
#include "optimization/solver/verified.hpp"

namespace motion_planner::optimization::comparison {

/** @brief 以独立完整能量乘法检查两次回代消去后的两个物理方程。
 * @param pieces 真实段数，至少两段。
 * @param strength 时空耦合比例，零强度必须逐元素退化为 Jump。
 * @return 时空残差、对称性、正功及零强度基线都符合要求时为真。
 */
inline bool checkCoupledProduct(Index pieces, double strength) {
    using Joint = trajectory::EnergyHessian<Vector::RowsAtCompileTime, degree>;
    constexpr double tolerance = 1e-9;
    auto request = zigzag(pieces, 0.38);
    const auto &seed = request.guide;
    const Coordinates coordinates(request, minimum_s, Conditioning{});
    Solution step;
    step.decision = coordinates.encode(seed);
    const Decision input = Decision::LinSpaced(step.decision.size(), -0.6, 0.9);
    const Decision probe = input.reverse();
    Decision physical;
    Decision scale;
    if (!coordinates.decode(step.decision, physical, scale)) {
        return false;
    }
    Curve curve;
    curve.generate(seed.points_m, request.head, request.tail, seed.durations_s);
    MetricOptions options;
    options.form = trajectory::EnergyForm::Jump;
    options.mode = MetricMode::Coupled;
    options.coupling = strength;
    MetricStats stats;
    EnergyInverse<degree> inverse(options, request.policy.weights);
    const auto output = inverse.apply(curve, coordinates, step, input, stats);
    const auto dual = inverse.apply(curve, coordinates, step, probe, stats);
    if (!output || !dual || stats.fallbacks || output->dot(input) <= 0.0
        || std::abs(output->dot(probe) - dual->dot(input)) > tolerance * input.squaredNorm()) {
        return false;
    }

    // 同一物理载荷下的第一次回代由空间模式提供，验证时间块使用该解而非最终空间解。
    options.mode = MetricMode::Spatial;
    EnergyInverse<degree> spatial(options, request.policy.weights);
    const auto first = spatial.apply(curve, coordinates, step, input, stats);
    if (!first || (strength == 0.0 && *first != *output)) {
        return false;
    }
    const double energy = request.policy.weights.energy;
    const double pi = std::acos(-1.0);
    const double shift = options.relative_shift * 2.0 * energy * pi * std::pow(pi / seed.durations_s.mean(), degree)
        + request.policy.weights.attraction;
    const auto axes = scale.tail(scale.size() - pieces);
    const double beta = options.spatial_gain * shift * axes.squaredNorm() / axes.size();
    Variables result;
    Variables base;
    Variables load;
    unpack(output->cwiseProduct(scale) / beta, pieces, result);
    unpack(first->cwiseProduct(scale) / beta, pieces, base);
    unpack(input.cwiseQuotient(scale), pieces, load);

    // 验证 Bu + ηCv = r_q 与 Dv + ηCᵀa = r_h，避免仅用正反向共享代码自检。
    Joint hessian;
    hessian.assemble(curve);
    const auto coupled = hessian.apply({result.points_m, strength * result.durations_s});
    const auto mixed = hessian.apply({base.points_m, Decision::Zero(pieces)});
    const RowPoints spatial_rhs = shift * result.points_m + energy * coupled.points;
    const Decision time_rhs = beta * result.durations_s.cwiseQuotient(scale.head(pieces).cwiseAbs2())
        + strength * energy * mixed.durations;
    return spatial_rhs.isApprox(load.points_m, tolerance) && time_rhs.isApprox(load.durations_s, tolerance);
}

/** @brief 验证缓存同时受空间漂移、时间漂移约束，并拒绝不支持的耦合配置。
 * @return 相同网格上的大幅位置变化也会触发线性化时为真。
 */
inline bool checkCoupling() {
    for (const double strength : {0.0, 0.25, 1.0}) {
        for (Index pieces : {2, 6, 32, 128}) {
            if (!checkCoupledProduct(pieces, strength)) {
                return false;
            }
        }
    }
    MetricOptions options;
    options.mode = MetricMode::Coupled;
    if (options.isValid()) {
        return false;
    }
    options.form = trajectory::EnergyForm::Jump;
    options.reuse_coupling = true;
    auto request = zigzag(4, 0.25);
    const Coordinates coordinates(request, minimum_s, Conditioning{});
    EnergyInverse<degree> inverse(options, request.policy.weights);
    MetricStats stats;
    Solution step;
    Curve curve;
    const auto evaluate = [&]() {
        const auto &guide = request.guide;
        curve.generate(guide.points_m, request.head, request.tail, guide.durations_s);
        step.decision = coordinates.encode(guide);
        return inverse.apply(curve, coordinates, step, Decision::Ones(step.decision.size()), stats);
    };
    if (!evaluate() || !evaluate() || stats.builds != 1) {
        return false;
    }
    request.guide.points_m *= 2.0;
    if (!evaluate() || stats.builds != 2) {
        return false;
    }
    request.guide.durations_s *= 2.0;
    return evaluate().has_value() && stats.builds == 3 && stats.fallbacks == 0;
}

}  // namespace motion_planner::optimization::comparison
