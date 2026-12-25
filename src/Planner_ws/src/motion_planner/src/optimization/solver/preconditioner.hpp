#pragma once

#include "optimization/solver/lbfgs.hpp"
#include <motion_planner/trajectory/spatial_hessian.hpp>

namespace motion_planner::optimization {

enum class MetricMode { Scalar, Spatial, SpatialAndTime };

struct MetricOptions {
    MetricMode mode = MetricMode::Scalar;
    trajectory::EnergyForm form = trajectory::EnergyForm::Gram;
    double relative_shift = 1.0;
    double refresh_ratio = 0.25;
    double spatial_gain = 4.0;
    double time_floor = 0.1;

    /** @brief 校验两类因子、刷新阈值和无量纲正则化参数。
     * @return 刷新阈值非负且其余尺度严格正且有限时为真。
     */
    bool isValid() const {
        const auto positive = [](double value) {
            return std::isfinite(value) && value > 0.0;
        };
        return (mode == MetricMode::Scalar || mode == MetricMode::Spatial || mode == MetricMode::SpatialAndTime)
            && (form == trajectory::EnergyForm::Jump || form == trajectory::EnergyForm::Gram)
            && positive(relative_shift) && positive(spatial_gain) && positive(time_floor)
            && refresh_ratio >= 0.0 && std::isfinite(refresh_ratio);
    }
};

struct MetricStats {
    int attempts = 0;
    int builds = 0;
    int fallbacks = 0;

    /** @brief 检查单次求解的度量工作量。
     * @return 每次方向至多组装一次、回退一次时为真。
     */
    bool isValid() const {
        return builds >= 0 && fallbacks >= 0 && builds <= attempts && fallbacks <= attempts;
    }
};

/** 仅在接受点更新的 L-BFGS 初始逆度量。每次求解独占缓存，不能跨请求共享。 */
template<int Degree>
class EnergyInverse {
    using Curve = typename Problem<Degree>::Curve;
    using Rows = typename Curve::Rows;
    static constexpr int dimension = Vector::RowsAtCompileTime;
    const MetricOptions options_;
    const Weights weights_;
    trajectory::SpatialHessian<dimension, Degree> matrix_;
    Decision grid_s_;
    double shift_ = 0.0;

    /** @brief 网格相对漂移超过阈值时按空间高频曲率的量纲刷新正定度量。
     * @param curve 当前被接受的 NUBS，串行借用。
     * @param[in,out] stats 单请求累计的重建次数。
     */
    void refresh(const Curve &curve, MetricStats &stats) {
        const auto &times = curve.durations();
        if (times.size() == grid_s_.size()
            && ((times - grid_s_).array().abs() / grid_s_.array()).maxCoeff() <= options_.refresh_ratio) {
            return;
        }

        // 频率 π/h 的单位幅值模式提供参考尺度，阻尼只改变搜索度量，不进入目标。
        const double pi = std::acos(-1.0);
        const double reference = 2.0 * weights_.energy * pi * std::pow(pi / times.mean(), Degree);
        const double shift = options_.relative_shift * reference + weights_.attraction;
        if (!(shift > 0.0 && std::isfinite(shift))) {
            throw std::runtime_error("invalid spatial damping");
        }
        ++stats.builds;
        matrix_.assemble(curve, {options_.form, weights_.energy, shift});
        matrix_.factor();
        shift_ = shift;
        grid_s_ = times;
    }

    /** @brief 按固定段形状估算时间曲率，对数时间比取 Gauss-Newton 对角。
     * @param curve 本次接受点的曲线，使用物理秒数重新计算段能量。
     * @param diagonal 时间与空间物理量对求解变量的雅可比对角。
     * @param[in,out] output 只修改时间块，按参考时间代价归一化。
     */
    void scaleTime(const Curve &curve, const Decision &diagonal, Decision &output) const {
        const auto &times = curve.durations();
        const double reference = weights_.time * times.mean();
        if (!(reference > 0.0)) {
            return;
        }
        for (Index piece = 0; piece < times.size(); ++piece) {
            const double duration = times(piece);
            const double squared = duration * duration;
            const double integral = trajectory::normalizedPieceEnergy(curve, piece);
            const double energy = weights_.energy * integral / std::pow(duration, Degree);
            const int neighbors = int(piece > 0) + int(piece + 1 < times.size());
            const double curvature = (Degree * (Degree + 1) * energy + neighbors * weights_.time_ratio) / squared
                + weights_.time / duration;
            const double mapped = curvature * diagonal(piece) * diagonal(piece);
            output(piece) *= reference / std::max(mapped, reference * options_.time_floor);
        }
    }

public:
    /** @brief 冻结请求的权重，构造时不分解网格。
     * @param options 已通过校验的预条件参数。
     * @param weights 与真实目标一致的非负代价权重。
     */
    EnergyInverse(const MetricOptions &options, const Weights &weights) : options_(options), weights_(weights) {}

    /** @brief 在两轮历史校正之间把无量纲梯度拉回米制，应用正定逆算子后恢复求解方向。
     * @param curve 当前接受点的曲线，不得读取拒绝点。
     * @param coordinates 本次求解固定的坐标映射。
     * @param step 已接受解，用于恢复映射导数。
     * @param input 经第一轮历史递推的无量纲向量。
     * @param[in,out] stats 分解与数值回退计数。
     * @return 同维逆度量作用，非有限、病态或失去下降性时为空，保留原标量路径。
     */
    std::optional<Decision> apply(const Curve &curve, const Coordinates &coordinates, const Solution &step,
                                  const Decision &input, MetricStats &stats) {
        ++stats.attempts;
        const Index pieces = curve.durations().size();
        Decision physical;
        Decision diagonal;
        if (step.decision.size() != input.size() || !coordinates.decode(step.decision, physical, diagonal)
            || diagonal.minCoeff() <= 0.0 || pieces + (pieces - 1) * dimension != input.size()) {
            ++stats.fallbacks;
            return std::nullopt;
        }
        Decision result = input;
        try {
            if (pieces > 1 && weights_.energy > 0.0) {
                refresh(curve, stats);
                const Eigen::Map<const Rows> scale(diagonal.data() + pieces, pieces - 1, dimension);
                const Eigen::Map<const Rows> force(input.data() + pieces, pieces - 1, dimension);
                const Rows response = matrix_.solve(force.cwiseQuotient(scale));
                const double normalization = shift_ * scale.squaredNorm() / scale.size();
                Eigen::Map<Rows> points(result.data() + pieces, pieces - 1, dimension);
                points = (options_.spatial_gain * normalization) * response.cwiseQuotient(scale);
            }
            if (options_.mode == MetricMode::SpatialAndTime) {
                scaleTime(curve, diagonal, result);
            }
            const double work = result.dot(input);
            if (result.allFinite() && work > 0.0 && std::isfinite(work)) {
                return result;
            }
        } catch (const std::runtime_error &) {
            // 分解或回代失败不得复用部分写入的因子，保留 L-BFGS 的标量方向。
            grid_s_.resize(0);
        }
        ++stats.fallbacks;
        return std::nullopt;
    }
};

}  // namespace motion_planner::optimization
