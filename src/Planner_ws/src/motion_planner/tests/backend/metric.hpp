#pragma once

#include "cases.hpp"
#include "optimization/solver/preconditioner.hpp"

namespace motion_planner::optimization::comparison {

/** @brief 检查物理逆算子到求解坐标的双侧缩放及接受网格缓存。
 * @param form 独立的空间能量计算路径。
 * @return 映射方向还原物理方程，小变化复用、超阈值重建且失败不污染缓存时为真。
 */
inline bool checkSpatialMetric(trajectory::EnergyForm form) {
    constexpr Index pieces = 6;
    constexpr double tolerance = 1e-10;
    auto request = zigzag(pieces, 0.38);
    const Coordinates coordinates(request, minimum_s, Conditioning{});
    MetricOptions options;
    options.form = form;
    options.mode = MetricMode::Spatial;
    const auto &weights = request.policy.weights;
    EnergyInverse<degree> metric(options, weights);
    MetricStats stats;
    Curve curve;
    Solution current;
    current.decision = coordinates.encode(request.guide);
    const Decision input = Decision::LinSpaced(current.decision.size(), -1.0, 1.0);
    auto &guide = request.guide;
    curve.generate(guide.points_m, request.head, request.tail, guide.durations_s);
    const auto output = metric.apply(curve, coordinates, current, input, stats);
    if (!output || output->head(pieces) != input.head(pieces) || stats.builds != 1) {
        return false;
    }

    // 独立计算空间变换后的正规方程，以另一种算子校验回代结果。
    const RowPoints axes = spatialScales(request, Conditioning{});
    const double pi = std::acos(-1.0);
    const double frequency = pi / guide.durations_s.mean();
    const double shift = options.relative_shift * 2.0 * weights.energy * pi * std::pow(frequency, degree)
        + weights.attraction;
    const double scale = options.spatial_gain * shift * axes.squaredNorm() / axes.size();
    const auto other = form == trajectory::EnergyForm::Gram ? trajectory::EnergyForm::Jump
                                                             : trajectory::EnergyForm::Gram;
    trajectory::SpatialHessian<Vector::RowsAtCompileTime, degree> matrix;
    matrix.assemble(curve, {other, weights.energy, shift});
    const Eigen::Map<const RowPoints> solved(output->data() + pieces, axes.rows(), axes.cols());
    const Eigen::Map<const RowPoints> source(input.data() + pieces, axes.rows(), axes.cols());
    const RowPoints product = matrix.apply(solved.cwiseProduct(axes)).cwiseProduct(axes);
    if (!product.isApprox(scale * source, tolerance)) {
        return false;
    }

    // 小幅漂移后空间方向必须仍是缓存网格的解，大幅变化按当前时长重新分解。
    const auto shiftGrid = [&](double ratio) {
        guide.durations_s *= ratio;
        current.decision = coordinates.encode(guide);
        curve.generate(guide.points_m, request.head, request.tail, guide.durations_s);
        return metric.apply(curve, coordinates, current, input, stats);
    };
    const auto frozen = shiftGrid(1.0 + options.refresh_ratio / 2.0);
    if (!frozen || !frozen->isApprox(*output, tolerance) || stats.builds != 1) {
        return false;
    }
    if (!shiftGrid(1.0 + options.refresh_ratio) || stats.builds != 2) {
        return false;
    }
    const Decision invalid = Decision::Zero(input.size());
    return !metric.apply(curve, coordinates, current, invalid, stats)
        && stats.attempts == 4 && stats.fallbacks == 1 && stats.isValid();
}

/** @brief 校验标量回退、独立时间对角和真实联合求解的接入契约。
 * @return 零历史时拒绝非正定作用，所有启用的度量实际参与求解且无数值回退时为真。
 */
inline bool checkMetric() {
    Solution current;
    current.gradient = Decision::Ones(Vector::RowsAtCompileTime);
    std::deque<detail::Update> history;
    const InitialInverse negative = [](const Solution &, const Decision &input) {
        return std::optional<Decision>(-input);
    };
    if (detail::direction(current, negative, history) != -current.gradient) {
        return false;
    }
    ExperimentOptions invalid;
    invalid.metric.relative_shift = 0.0;
    if (invalid.isValid()) {
        return false;
    }

    // 两种度量独立检验，软限优化后均须通过硬限连续复核。
    const auto hard = zigzag(4, 0.5);
    const auto soft = reserveForReplay(hard);
    for (auto form : {trajectory::EnergyForm::Jump, trajectory::EnergyForm::Gram}) {
        if (!checkSpatialMetric(form)) {
            return false;
        }
        ExperimentOptions options;
        options.metric.form = form;
        options.metric.mode = MetricMode::SpatialAndTime;
        const auto result = ExperimentSolver<degree>(soft, hard, options).solve();
        if (!result.isValid() || result.metric.builds == 0 || result.metric.fallbacks != 0
            || result.metric.attempts < result.iterations) {
            return false;
        }
    }
    const auto scalar = ExperimentSolver<degree>(soft, hard, ExperimentOptions{}).solve();
    return scalar.isValid() && scalar.metric.attempts == 0;
}

}  // namespace motion_planner::optimization::comparison
