#pragma once

#include "detail/energy_band.hpp"
#include "detail/clamped_response.hpp"
#include "minimum_energy.hpp"

namespace motion_planner::trajectory {

enum class EnergyForm { Jump, Gram };

/** 物理内点度量 weight * ∇²E + shift * I，默认对应未经正则化的积分 Hessian。 */
struct EnergyMetric {
    EnergyForm form = EnergyForm::Gram;
    double weight = 1.0;
    double shift = 0.0;

    /** @brief 检查能量权重和物理位置对角阻尼。
     * @return 两项非负有限且至少一项严格为正时为真。
     */
    bool isValid() const {
        return (form == EnergyForm::Jump || form == EnergyForm::Gram)
            && weight >= 0.0 && std::isfinite(weight) && shift >= 0.0 && std::isfinite(shift)
            && (weight > 0.0 || shift > 0.0);
    }
};

/** 固定时长和两端全部物理导数，对内点作精确二阶作用。实例独占网格快照。
 *  组装、分解串行执行，分解成功后只读求解可并发。零个内点对应空算子。
 */
template<int Dim, int Degree>
class SpatialHessian {
    using Curve = NUBSTrajectory<Dim, Degree>;
    using Index = Eigen::Index;
    static constexpr int rank = Curve::derivative_order;
    static constexpr int width = Curve::width;
    static constexpr int order = Degree + 1;
    using GramBand = detail::EnergyBand<Degree>;
    using JumpBand = detail::EnergyBand<rank>;
    using Projection = Eigen::Matrix<double, rank, order>;
    using Local = Eigen::Matrix<double, order, order>;

    detail::EnergyBand<width> interpolation_;
    detail::BlockThomas<width> interpolation_factors_;
    JumpBand jump_;
    detail::BlockThomas<rank> jump_factors_;
    GramBand gram_;
    GramBand gram_factors_;
    EnergyMetric metric_;
    Eigen::VectorXd times_s_;
    Index rows_ = 0;
    bool assembled_ = false;
    bool factored_ = false;

public:
    using Rows = typename Curve::Rows;

    /** @brief 复制已成功生成的插值因子，并在指定基底直接组装带阵。
     * @param curve 单次调用期间只读借用，随后原实例可以换网格或析构。
     * @param metric 位置物理单位下的能量权重及 Hessian 对角阻尼。
     * @throws std::invalid_argument 配置无效。轨迹未生成或系数溢出时抛异常。
     */
    void assemble(const Curve &curve, const EnergyMetric &metric = {}) {
        assembled_ = false;
        factored_ = false;
        if (!metric.isValid()) {
            throw std::invalid_argument("NUBS: invalid energy metric");
        }
        rows_ = curve.reducedRows();
        metric_ = metric;
        times_s_ = curve.times_s_;
        interpolation_factors_ = curve.solver_;
        interpolation_.reset(rows_);
        if (metric.form == EnergyForm::Jump) {
            jump_.reset(rows_);
        } else {
            gram_.reset(rows_);
        }

        // 夹持端点在空间变分中为零。常数行给出 A，最高次行或正交投影给出能量。
        for (Index piece = 0; piece <= rows_; ++piece) {
            const auto &map = curve.maps_[piece].map();
            const double inverse = 1.0 / curve.times_s_(piece);
            double scale = metric.weight;
            for (int power = 0; power < Degree; ++power) {
                scale *= inverse;
            }
            if (!std::isfinite(scale) || (metric.weight > 0.0 && scale == 0.0)) {
                throw std::runtime_error("NUBS: invalid energy scaling");
            }
            if (piece > 0) {
                addInterpolation(piece, map);
            }
            if (metric.form == EnergyForm::Jump) {
                addJump(piece, map, scale);
            } else {
                addGram(piece, map, scale);
            }
        }
        assembled_ = true;
    }

    /** @brief 分解 L + 阻尼项或 2R + 阻尼项，所有空间维度共用因子。
     * @throws std::runtime_error 主元不可用时拒绝解算，已组装的乘法仍可用。
     */
    void factor() {
        if (!assembled_) {
            throw std::logic_error("NUBS: energy matrix not assembled");
        }
        factored_ = false;
        if (metric_.form == EnergyForm::Jump) {
            jump_factors_.reset(rows_);
            for (Index row = 0; row < rows_; ++row) {
                jump_factors_.setRow(row, row - rank, jump_.band(row));
            }
            jump_factors_.factor();
        } else {
            gram_factors_ = gram_;
            gram_factors_.factorSymmetric();
        }
        factored_ = true;
    }

    /** @brief 对固定网格应用空间 Hessian，使用已有的 A 及转置追赶因子。
     * @param direction 各行为空间插值点扰动，世界系米制。
     * @return 物理梯度增量。非法输入或数值溢出时抛异常。
     */
    Rows apply(const Rows &direction) const {
        validate(direction);
        Rows controls = direction;
        interpolation_factors_.template solve<false>(controls, 0);
        Rows result;
        if (metric_.form == EnergyForm::Jump) {
            result = jump_.template multiply<false>(controls);
        } else {
            result = gram_.template multiply<false>(controls);
            interpolation_factors_.template solve<true>(result, 0);
        }
        if (!result.allFinite()) {
            throw std::runtime_error("NUBS: non-finite Hessian product");
        }
        return result;
    }

    /** @brief 对分解过的空间度量执行逆作用，拒绝非正能量或超限残差。
     * @param rhs 世界系内点梯度，每列一个空间轴。
     * @param relative_tolerance 各轴带系统右端项的相对残差上限。
     * @return 插值点增量，单段返回零行。未分解、病态或非有限解抛异常。
     */
    Rows solve(const Rows &rhs, double relative_tolerance = 1e-6) const {
        validate(rhs);
        if (!factored_) {
            throw std::logic_error("NUBS: missing energy factor");
        }
        if (!(relative_tolerance > 0.0 && std::isfinite(relative_tolerance))) {
            throw std::invalid_argument("NUBS: invalid residual tolerance");
        }
        if (rows_ == 0) {
            return rhs;
        }

        // L 形式直接追赶，Gram 形式先乘 Aᵀ。残差在实际分解的坐标下检查。
        const bool jump = metric_.form == EnergyForm::Jump;
        const Rows load = jump ? rhs : interpolation_.template multiply<true>(rhs);
        Rows controls = load;
        if (jump) {
            jump_factors_.template solve<false>(controls, 0);
        } else {
            gram_factors_.solveSymmetric(controls);
        }
        const Rows product = jump ? jump_.template multiply<false>(controls)
                                  : gram_.template multiply<false>(controls);
        Rows result = interpolation_.template multiply<false>(controls);
        if (!product.allFinite() || !result.allFinite()) {
            throw std::runtime_error("NUBS: non-finite inverse product");
        }
        for (Index axis = 0; axis < Dim; ++axis) {
            const double residual = (product.col(axis) - load.col(axis)).cwiseAbs().maxCoeff();
            const double reference = load.col(axis).cwiseAbs().maxCoeff();
            const double work = result.col(axis).dot(rhs.col(axis));
            if (residual > relative_tolerance * reference || !std::isfinite(work)
                || (reference > 0.0 && !(work > 0.0))) {
                throw std::runtime_error("NUBS: unreliable energy solve");
            }
        }
        return result;
    }

    /** @brief 无阻尼求解结果，显式报告是否因带阵失效切换到同一算子的解析响应。
     */
    struct Response {
        Rows values;
        bool used_green = false;
    };

    /** @brief 首次调用延迟分解，带阵失效时保持原物理度量，绝不暗加阻尼。
     * @param rhs 各轴物理内点力。实例只允许串行调用。
     * @return 逆作用及路径标志。非零阻尼不适用 Green 核，拒绝该调用。
     */
    Response solveUndamped(const Rows &rhs) {
        validate(rhs);
        if (metric_.shift != 0.0) {
            throw std::invalid_argument("NUBS: expected unshifted metric");
        }
        try {
            if (!factored_) {
                factor();
            }
            return {solve(rhs), false};
        } catch (const std::runtime_error &) {
            return {detail::clampedResponse<rank>(times_s_, rhs, metric_.weight), true};
        }
    }

private:
    /** @brief 校验网格快照和输入内点数。
     * @param values 每行一个世界系向量，不含边界点。
     */
    void validate(const Rows &values) const {
        if (!assembled_ || values.rows() != rows_ || !values.allFinite()) {
            throw std::invalid_argument("NUBS: invalid Hessian input");
        }
    }

    /** @brief 从右段常数行复制 A，并累加位置阻尼 λA 或 λAᵀA。
     * @param piece 内结点右侧的零起段号。
     * @param map 当前段的控制点提取矩阵。
     */
    void addInterpolation(Index piece, const Local &map) {
        const Index row = piece - 1;
        const Index start = piece - rank;
        const Index end = std::min(rows_, start + Degree);
        for (Index column = std::max<Index>(0, start); column < end; ++column) {
            const double value = map(0, column - start);
            interpolation_.at(row, column) = value;
            if (metric_.form == EnergyForm::Jump) {
                jump_.at(row, column) += metric_.shift * value;
            } else if (metric_.shift > 0.0) {
                for (Index other = std::max<Index>(0, start); other < end; ++other) {
                    gram_.at(column, other) += metric_.shift * value * map(0, other - start);
                }
            }
        }
    }

    /** @brief 左段末端与右段起点最高阶导数的跳跃产生内点梯度。
     * @param piece 零起段号。
     * @param map 当前段提取矩阵。
     * @param scale 权重乘物理秒数的负 Degree 次幂。
     */
    void addJump(Index piece, const Local &map, double scale) {
        double multiplier = rank % 2 == 1 ? 2.0 : -2.0;
        for (int power = 1; power <= Degree; ++power) {
            multiplier *= power;
        }
        const Index start = piece - rank;
        const Index end = std::min(rows_, start + order);
        for (Index column = std::max<Index>(0, start); column < end; ++column) {
            const double value = multiplier * scale * map(Degree, column - start);
            if (piece > 0) {
                jump_.at(piece - 1, column) -= value;
            }
            if (piece < rows_) {
                jump_.at(piece, column) += value;
            }
        }
    }

    /** @brief 用移位 Legendre 模态的外积独立构造 2R，避免高阶幂基直接相消。
     * @param piece 零起段号。
     * @param map 当前段提取矩阵。
     * @param scale 权重乘物理秒数的负 Degree 次幂。
     */
    void addGram(Index piece, const Local &map, double scale) {
        constexpr auto weights = detail::Legendre<rank>::projection();
        Projection modes;
        for (int mode = 0; mode < rank; ++mode) {
            modes.row(mode) = weights[mode][mode] * map.row(rank + mode);
            for (int power = mode + 1; power < rank; ++power) {
                modes.row(mode) += weights[power][mode] * map.row(rank + power);
            }
            modes.row(mode) *= std::sqrt(2.0 * scale * (2 * mode + 1));
        }

        // 保留落在内部自由控制点范围的局部主子块。
        const Local local = modes.transpose() * modes;
        const Index start = piece - rank;
        const Index end = std::min(rows_, start + order);
        for (Index row = std::max<Index>(0, start); row < end; ++row) {
            for (Index column = std::max<Index>(0, start); column < end; ++column) {
                gram_.at(row, column) += local(row - start, column - start);
            }
        }
    }
};

}  // namespace motion_planner::trajectory
