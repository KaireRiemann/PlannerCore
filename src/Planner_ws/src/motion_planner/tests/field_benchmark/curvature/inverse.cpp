#include "curvature/inverse.hpp"
#include "config/replay_options.hpp"
#include <DiffCorridor.hpp>
#include <Eigen/Eigenvalues>

namespace forest {
Eigen::Matrix3d spatialCurvature(const Field &field, const opt::Vector &point_m,
                                 const opt::Policy &loss, Metric metric) {
    if (!field || !loss.isValid() || (metric != Metric::Outer && metric != Metric::Analytic)) {
        throw std::invalid_argument("invalid spatial curvature");
    }
    const auto jet = field->queryHessian(point_m);
    if (!jet) {
        throw std::runtime_error("Hessian query failed");
    }
    const double scale_m = loss.position_scale_m;
    const double residual = (jet.value_m + loss.soft_margin_m) / scale_m;
    if (residual <= 0) {
        return Eigen::Matrix3d::Zero();
    }

    // 与 penalize 的分段三次斜率一致，线性区仍保留原场的曲率。
    const double ratio = std::min(1.0, residual / loss.smoothing);
    const double slope = ratio * ratio * (3 - 2 * ratio);
    const double curvature = 6 * ratio * (1 - ratio) / loss.smoothing;
    Eigen::Matrix3d matrix = (curvature / scale_m) * jet.gradient * jet.gradient.transpose();
    if (metric == Metric::Analytic) {
        matrix += slope * jet.hessian;
    }
    return (loss.weights.penalty[opt::Position] / scale_m) * matrix;
}

FieldInverse::FieldInverse(const Problem &hard, const opt::Policy &soft, const opt::Coordinates &coordinates,
                           Field field, Metric metric, Trial &trial)
    : hard_(hard), coordinates_(coordinates), field_(std::move(field)), metric_(metric), trial_(trial),
      loss_(soft), energy_(opt::parseMetric("coupled_quarter"), hard.policy.weights) {
    loss_.weights.penalty[opt::Position] = hard.policy.weights.penalty[opt::Position];
}

opt::Decision FieldInverse::pullback(opt::Index piece, double phase, const opt::Vector &axis,
                                     const opt::Decision &diagonal) {
    // 独立工作区避免反传覆盖真实目标的伴随缓存。
    const auto count = adjoint_.durations().size();
    Problem::Curve::Blocks partials(count, Problem::Curve::Coefficients::Zero());
    opt::Decision direct = opt::Decision::Zero(count);
    adjoint_.addSampleGradient(piece, phase, opt::Position, axis, partials, direct);
    Problem::Curve::Gradient gradient;
    adjoint_.backward(partials, direct, gradient);
    opt::Decision packed;
    opt::pack(gradient.durations, gradient.points, packed);
    return diagonal.cwiseProduct(packed);
}

std::optional<opt::Decision> FieldInverse::correct(const opt::Solution &step, const opt::Variables &state,
                                                   const opt::Sample &sample, const opt::Decision &base) {
    // 1. 仅保留最强的正特征对，按本次物理积分权及参考段时间成本无量纲化。
    const auto matrix = spatialCurvature(field_, sample.state[opt::Position], loss_, metric_);
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> spectrum(matrix);
    if (spectrum.info() != Eigen::Success) {
        throw std::runtime_error("invalid curvature spectrum");
    }
    constexpr int strongest = opt::Vector::RowsAtCompileTime - 1;
    const double peak = spectrum.eigenvalues()(strongest);
    if (peak <= 0) {
        return std::nullopt;
    }
    const auto &times = state.durations_s;
    const double local_s = sample.elapsed_s - times.head(sample.piece).sum();
    const double index = std::round(loss_.intervals * local_s / times(sample.piece));
    const double phase = index / loss_.intervals;
    const double trapezoid = phase == 0 || phase == 1 ? 0.5 : 1.0;
    const double measure_s = trapezoid * times(sample.piece) / loss_.intervals;
    const double strength = peak * measure_s / (loss_.weights.time * times.mean());

    // 2. 使用现有 NUBS 伴随得到精确的时空采样雅可比转置，重用同一 Jump 分解。
    opt::Decision physical;
    opt::Decision diagonal;
    if (!coordinates_.decode(step.decision, physical, diagonal) || !std::isfinite(strength)) {
        throw std::runtime_error("invalid curvature scale");
    }
    adjoint_.generate(state.points_m, hard_.head, hard_.tail, times);
    const auto load = pullback(sample.piece, phase, spectrum.eigenvectors().col(strongest), diagonal);
    opt::MetricStats extra;
    const auto response = energy_.apply(adjoint_, coordinates_, step, load, extra);
    if (!response || extra.fallbacks) {
        throw std::runtime_error("singular curvature load");
    }

    // 3. Sherman-Morrison 修正只改变搜索方向，不修改真实目标或 Wolfe 判断。
    const double denominator = 1 + strength * load.dot(*response);
    if (!std::isfinite(denominator) || denominator < 1) {
        throw std::runtime_error("nonpositive rank correction");
    }
    return base - (strength * load.dot(base) / denominator) * *response;
}

std::optional<opt::Decision> FieldInverse::apply(const Problem::Curve &curve, const opt::Variables &state,
                                                 const ActiveSet &active,
                                                 const opt::Solution &step, const opt::Decision &input) {
    const auto previous = trial_.solution.metric.fallbacks;
    const auto base = energy_.apply(curve, coordinates_, step, input, trial_.solution.metric);
    if (!base || !active.deepest || metric_ == Metric::Coupled || previous != trial_.solution.metric.fallbacks) {
        return base;
    }

    // 任何不可靠的修正都保留已验证正功的原耦合方向，保留统计以区别无激活。
    auto &stats = trial_.curvature;
    ++stats.active;
    try {
        const auto corrected = metric_ == Metric::Woodbury
            ? multiple(step, state, active, *base)
            : correct(step, state, *active.deepest, *base);
        if (corrected && corrected->allFinite() && corrected->dot(input) > 0) {
            ++stats.updates;
            return corrected;
        }
        stats.fallback += static_cast<int>(corrected.has_value());
    } catch (const std::runtime_error &) {
        ++stats.fallback;
    }
    return base;
}
}
