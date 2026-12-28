#include "curvature/woodbury.hpp"
#include "curvature/inverse.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

namespace forest {
opt::Decision woodbury(const Eigen::MatrixXd &loads, const Eigen::MatrixXd &responses,
                       const opt::Decision &base) {
    if (loads.rows() != base.size() || responses.rows() != base.size() || loads.cols() == 0 ||
        loads.cols() != responses.cols() || !loads.allFinite() || !responses.allFinite() || !base.allFinite()) {
        throw std::invalid_argument("invalid curvature columns");
    }

    // 实际的两次回代有舍入误差，独立生成对称副本后再加入单位阵。
    const Eigen::MatrixXd gram = loads.transpose() * responses;
    Eigen::MatrixXd small = 0.5 * (gram + gram.transpose());
    small.diagonal().array() += 1;
    const Eigen::LLT<Eigen::MatrixXd> factor(small);
    if (!small.allFinite() || factor.info() != Eigen::Success) {
        throw std::runtime_error("invalid Woodbury factor");
    }
    const opt::Decision weights = factor.solve(loads.transpose() * base);
    const opt::Decision correction = responses * weights;
    if (!correction.allFinite()) {
        throw std::runtime_error("non-finite low rank response");
    }
    return base - correction;
}

std::optional<opt::Decision> FieldInverse::multiple(const opt::Solution &step, const opt::Variables &state,
                                                    const ActiveSet &active, const opt::Decision &base) {
    opt::Decision physical;
    opt::Decision diagonal;
    if (!active.isValid() || !coordinates_.decode(step.decision, physical, diagonal)) {
        throw std::runtime_error("invalid active set");
    }
    const auto &times = state.durations_s;
    adjoint_.generate(state.points_m, hard_.head, hard_.tail, times);
    Eigen::MatrixXd loads(base.size(), active.regions.size());
    Eigen::MatrixXd responses(base.size(), active.regions.size());
    opt::Index rank = 0;

    // 每个区域保留一个正主方向，与单点消融共用物理积分权、时间尺度和时空伴随。
    for (const auto &sample : active.regions) {
        const auto matrix = spatialCurvature(field_, sample.state[opt::Position], loss_, Metric::Analytic);
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> spectrum(matrix);
        if (spectrum.info() != Eigen::Success) {
            throw std::runtime_error("invalid regional spectrum");
        }
        constexpr int strongest = opt::Vector::RowsAtCompileTime - 1;
        const double peak = spectrum.eigenvalues()(strongest);
        if (peak <= 0) {
            continue;
        }

        // 从绝对采样时间恢复固定梯形网格节点，端点使用半权。
        const double local_s = sample.elapsed_s - times.head(sample.piece).sum();
        const double index = std::round(loss_.intervals * local_s / times(sample.piece));
        const double phase = index / loss_.intervals;
        const double weight = phase == 0 || phase == 1 ? 0.5 : 1.0;
        const double measure_s = weight * times(sample.piece) / loss_.intervals;
        const double strength = peak * measure_s / (loss_.weights.time * times.mean());
        const auto load = pullback(sample.piece, phase, spectrum.eigenvectors().col(strongest), diagonal);
        if (!load.allFinite() || !std::isfinite(strength)) {
            throw std::runtime_error("invalid regional load");
        }
        if (load.isZero()) {
            continue;
        }

        // 当前线性化点固定，所有载荷必须经过同一能量分解。
        opt::MetricStats extra;
        const auto response = energy_.apply(adjoint_, coordinates_, step, load, extra);
        if (!response || extra.fallbacks) {
            throw std::runtime_error("invalid regional inverse");
        }
        const double scale = std::sqrt(strength);
        loads.col(rank) = scale * load;
        responses.col(rank) = scale * *response;
        ++rank;
    }
    if (!rank) {
        return std::nullopt;
    }

    // 仅组装激活方向维数的小系统，不形成全决策 Hessian。
    auto &stats = trial_.curvature;
    stats.max_rank = std::max(stats.max_rank, static_cast<int>(rank));
    stats.multi_updates += static_cast<int>(rank > 1);
    return woodbury(loads.leftCols(rank), responses.leftCols(rank), base);
}
}
