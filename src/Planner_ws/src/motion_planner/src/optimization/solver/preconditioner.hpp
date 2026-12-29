#pragma once

#include "optimization/solver/verified.hpp"
#include <motion_planner/trajectory/spatial_hessian.hpp>
#include <motion_planner/trajectory/energy_hessian.hpp>

namespace motion_planner::optimization {

enum class MetricMode { Scalar, Spatial, SpatialAndTime, Coupled };

struct MetricOptions {
    MetricMode mode = MetricMode::Scalar;
    trajectory::EnergyForm form = trajectory::EnergyForm::Gram;
    double relative_shift = 1.0;
    double refresh_ratio = 0.25;
    double spatial_gain = 4.0;
    double time_floor = 0.1;
    // 两次逆作用的联合舍入误差预算，仅用于推导短段阻尼下限。
    static constexpr double joint_roundoff_budget = 1e-6;
    double coupling = 1.0;
    bool reuse_coupling = false;
    double shape_drift = 1.0;

    /** @brief 校验两类因子、刷新阈值和无量纲正则化参数。
     * @return 刷新阈值非负且其余尺度严格正且有限时为真。
     */
    bool isValid() const {
        const auto positive = [](double value) {
            return std::isfinite(value) && value > 0.0;
        };
        const bool spatial = mode == MetricMode::Spatial || mode == MetricMode::SpatialAndTime;
        const bool coupled = mode == MetricMode::Coupled && form == trajectory::EnergyForm::Jump;
        return (mode == MetricMode::Scalar || spatial || coupled)
            && coupling >= 0.0 && coupling <= 1.0 && positive(shape_drift)
            && (form == trajectory::EnergyForm::Jump || form == trajectory::EnergyForm::Gram)
            && positive(relative_shift) && positive(spatial_gain) && positive(time_floor)
            && refresh_ratio >= 0.0 && std::isfinite(refresh_ratio);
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
    trajectory::EnergyHessian<dimension, Degree> joint_;
    Decision shape_;
    Decision grid_s_;
    double shift_ = 0.0;

    /** @brief 判断是否需要实际构建混合块。
     * @return 零强度严格沿用原空间缓存和单次回代。
     */
    bool coupled() const {
        return options_.mode == MetricMode::Coupled && options_.coupling > 0.0;
    }

    /** @brief 同时限制冻结网格和无量纲空间点偏移，防止混用不同线性化点。
     * @param times 当前段时长，秒。
     * @param step 本次已接受的求解点。
     * @return 未超过两项阈值且有成功分解的完整缓存时为真。
     */
    bool reusable(const Decision &times, const Solution &step) const {
        if (times.size() != grid_s_.size()
            || ((times - grid_s_).array().abs() / grid_s_.array()).maxCoeff() > options_.refresh_ratio) {
            return false;
        }
        if (!coupled()) {
            return true;
        }
        const Index coordinates = step.decision.size() - times.size();
        return options_.reuse_coupling && shape_.size() == coordinates
            && (shape_ - step.decision.tail(coordinates)).cwiseAbs().maxCoeff() <= options_.shape_drift;
    }

    /** @brief 网格相对漂移超过阈值时按空间高频曲率的量纲刷新正定度量。
     * @param curve 当前被接受的 NUBS，串行借用。
     * @param step 当前无量纲接受点，用于形状变化检查。
     * @param[in,out] stats 单请求累计的重建次数。
     */
    void refresh(const Curve &curve, const Solution &step, MetricStats &stats) {
        const auto &times = curve.durations();
        if (reusable(times, step)) {
            return;
        }

        // 频率 π/h 的单位幅值模式提供参考尺度，阻尼只改变搜索度量，不进入目标。
        const double pi = std::acos(-1.0);
        const double reference = 2.0 * weights_.energy * pi * std::pow(pi / times.mean(), Degree);
        double relative = options_.relative_shift;
        if (coupled()) {
            // 能量按 h^(-p) 缩放，连续两次回代的相对放大量可能达到该比值的平方。
            const double contrast = std::pow(times.mean() / times.minCoeff(), Degree);
            constexpr double epsilon = std::numeric_limits<double>::epsilon();
            const double floor = contrast * std::sqrt(epsilon / MetricOptions::joint_roundoff_budget);
            relative = std::max(relative, floor);
        }
        const double shift = relative * reference + weights_.attraction;
        if (!(shift > 0.0 && std::isfinite(shift))) {
            throw std::runtime_error("invalid spatial damping");
        }
        ++stats.builds;
        matrix_.assemble(curve, {options_.form, weights_.energy, shift});
        matrix_.factor();
        shift_ = shift;
        if (coupled()) {
            joint_.linearize(curve);
            shape_ = step.decision.tail(step.decision.size() - times.size());
        }
        grid_s_ = times;
    }

    /** @brief 在首次 Jump 解上消去空间载荷，用第二次回代计算时长引起的空间补偿。
     * @param force 已转换为物理单位的空间对偶方向。
     * @param diagonal 物理变量对求解坐标的一阶导数。
     * @param beta 空间归一化系数，时间 Schur 补取 beta 乘时间雅可比逆平方。
     * @param[in,out] response 第一次空间解，全部有限性检查通过后提交补偿。
     * @param[in,out] result 初始为输入向量，更新无量纲时间块。
     */
    void compensate(const Rows &force, const Decision &diagonal, double beta,
                    Rows &response, Decision &result) const {
        const Index count = grid_s_.size();
        const auto time_scale = diagonal.head(count);
        const double strength = options_.coupling;
        const double energy = weights_.energy;

        // Pᵀr = Kᵀ(w a) + Uᵀ(λa-r)，先合并同一位置上的对偶载荷。
        const Decision mixed = joint_.transpose(response, 0.0, energy)
            + joint_.transpose(shift_ * response - force, 1.0, 0.0);
        const Decision time = result.head(count) - strength * time_scale.cwiseProduct(mixed);
        const Decision seconds = time_scale.cwiseProduct(time) / beta;
        if (!seconds.allFinite()) {
            throw std::runtime_error("invalid Schur solution");
        }

        // 解 B⁻¹(wK+λU)v，保留同一分解与同一接受点的 U、K。
        const Rows adjusted = matrix_.solve(joint_.multiply(seconds, shift_, energy));
        const Rows combined = response + strength * (joint_.multiply(seconds, 1.0, 0.0) - adjusted);
        if (!combined.allFinite() || !time.allFinite()) {
            throw std::runtime_error("invalid coupled correction");
        }
        response = combined;
        result.head(count) = time;
    }

    /** @brief 计算空间和可选的混合逆作用，第二次求解失败时保留第一次有效方向。
     * @param curve 当前真实目标的接受点。
     * @param step 已接受决策及真实梯度。
     * @param diagonal 时间和位置对求解坐标的对角导数。
     * @param[in,out] result 第一轮递推输出，成功后替换为初始逆度量作用。
     * @param[in,out] stats 单请求组装和回退计数。
     */
    void scaleSpace(const Curve &curve, const Solution &step, const Decision &diagonal,
                    Decision &result, MetricStats &stats) {
        refresh(curve, step, stats);
        const Index pieces = curve.durations().size();
        const Eigen::Map<const Rows> scale(diagonal.data() + pieces, pieces - 1, dimension);
        Eigen::Map<Rows> points(result.data() + pieces, pieces - 1, dimension);
        const Rows force = points.cwiseQuotient(scale);
        Rows response = matrix_.solve(force);
        const double normalization = shift_ * scale.squaredNorm() / scale.size();
        const double beta = options_.spatial_gain * normalization;
        if (coupled()) {
            try {
                compensate(force, diagonal, beta, response, result);
            } catch (const std::runtime_error &) {
                ++stats.fallbacks;
                grid_s_.resize(0);
            }
        }
        points = beta * response.cwiseQuotient(scale);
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
        const int previous_fallbacks = stats.fallbacks;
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
                scaleSpace(curve, step, diagonal, result, stats);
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
        stats.fallbacks = previous_fallbacks + 1;
        return std::nullopt;
    }
};

/** 仅供固定边界的离线对照试验。 */
struct ExperimentOptions : SolveOptions {
    MetricOptions metric;

    /** @brief 同时检查求解与度量配置。
     * @return 所有配置合法时为真。
     */
    bool isValid() const {
        return SolveOptions::isValid() && metric.isValid();
    }

    /** @brief 每轮离线求解独立构建逆度量缓存。
     * @param objective 仅借用至本轮最小化返回的目标工作区。
     * @param coordinates 本轮固定坐标。
     * @param weights 物理代价权重。
     * @param[out] stats 本轮组装与回退计数。
     * @return 标量模式返回空，其余回调仅供本轮串行调用。
     */
    template<int Degree>
    InitialInverse makeInverse(const Objective<Degree> &objective, const Coordinates &coordinates,
                               const Weights &weights, MetricStats &stats) const {
        if (metric.mode == MetricMode::Scalar) {
            return {};
        }
        return [&, cache = EnergyInverse<Degree>(metric, weights)](
                   const Solution &step, const Decision &input) mutable {
            return cache.apply(objective.curve(), coordinates, step, input, stats);
        };
    }
};

template<int Degree>
using ExperimentSolver = VerifiedSolver<Degree, ExperimentOptions>;

}  // namespace motion_planner::optimization
