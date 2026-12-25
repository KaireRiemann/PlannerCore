#pragma once

#include "detail/knot_jet.hpp"
#include "minimum_energy.hpp"

namespace motion_planner::trajectory {

/** 固定物理边界的最小能量二阶算子。组装独占，成功后只读作用可并发，与原轨迹解耦。 */
template<int Dim, int Degree>
class EnergyHessian {
    using Curve = NUBSTrajectory<Dim, Degree>;
    using Jet = detail::KnotJet<Dim, Degree>;
    using Band = typename Jet::Band;
    using Index = Eigen::Index;
    static constexpr int rank = Curve::derivative_order;
    static constexpr int order = Degree + 1;
    static constexpr int center = Degree - 1;
    static constexpr double jump = rank % 2 == 1 ? 2.0 : -2.0;
    using Polygon = Eigen::Matrix<double, order, Dim>;
    using Weights = Eigen::Matrix<double, order, 1>;

public:
    using Rows = typename Curve::Rows;
    struct Variation {
        Rows points;
        Eigen::VectorXd durations;

        /** @brief 检查内点矩阵和物理时间向量的有限性与拓扑。
         * @return 至少一段且每一项有限时为真。
         */
        bool isValid() const {
            return durations.size() == points.rows() + 1 && points.allFinite() && durations.allFinite();
        }
    };

    /** @brief 只组装固定自由控制点下的 U 和 K，用于两次 Jump 逆作用。
     * @param curve 已成功生成的轨迹，调用后可以换网格。无效曲线或非有限导数抛异常。
     */
    void linearize(const Curve &curve) {
        build<false>(curve);
    }

    /** @brief 额外组装 Hamiltonian 和控制点导数，保存一次插值追赶所需因子。
     * @param curve 已生成的轨迹，单位秒和统一空间单位。组装失败禁止继续使用。
     */
    void assemble(const Curve &curve) {
        build<true>(curve);
    }

    /** @brief 局部带乘 (position_weight U + jump_weight K) δh。
     * @param times 每段独立时间方向（秒）。
     * @param position_weight 对插值位置敏感度的乘子。
     * @param jump_weight 对未加权空间能量梯度敏感度的乘子。
     * @return 每行一个内点，空系统返回零行，形状或数值异常时抛异常。
     */
    Rows multiply(const Eigen::VectorXd &times, double position_weight, double jump_weight) const {
        validate(times.size(), times.allFinite(), position_weight, jump_weight);
        Rows result(count_ - 1, Dim);
        Eigen::VectorXd padded = Eigen::VectorXd::Zero(count_ + 2 * center);
        padded.segment(center, count_) = times;
        typename Curve::State previous = Curve::State::Zero();
        for (Index piece = 0; piece < count_; ++piece) {
            const auto local = padded.template segment<2 * Degree - 1>(piece);
            const typename Curve::State current = top_[piece].transpose() * local;
            if (piece > 0) {
                result.row(piece - 1) = position_weight * (local.transpose() * knots_[piece - 1])
                    + (jump_weight * jump) * (previous - current).transpose();
            }
            previous = current;
        }
        if (!result.allFinite()) {
            throw std::runtime_error("NUBS: invalid time sensitivity");
        }
        return result;
    }

    /** @brief 对同一带矩阵做转置作用，逆向散射时丢弃两端补零槽。
     * @param points 内点各轴的对偶方向。
     * @param position_weight U 的乘子。
     * @param jump_weight K 的乘子。
     * @return 时间对偶向量，未组装、形状不符或数值不可靠时抛异常。
     */
    Eigen::VectorXd transpose(const Rows &points, double position_weight, double jump_weight) const {
        validate(points.rows() + 1, points.allFinite(), position_weight, jump_weight);
        Eigen::VectorXd padded = Eigen::VectorXd::Zero(count_ + 2 * center);
        for (Index row = 0; row < points.rows(); ++row) {
            const auto load = points.row(row).transpose();
            auto right = padded.template segment<2 * Degree - 1>(row + 1);
            right.noalias() += position_weight * knots_[row] * load;
            const typename Curve::State force = (jump_weight * jump) * load;
            padded.template segment<2 * Degree - 1>(row).noalias() += top_[row] * force;
            right.noalias() -= top_[row + 1] * force;
        }
        if (!padded.allFinite()) {
            throw std::runtime_error("NUBS: invalid transpose sensitivity");
        }
        return padded.segment(center, count_);
    }

    /** @brief 在物理插值坐标中计算完整联合能量 Hessian 向量积。
     * @param direction 与当前网格同形的内点和段时长扰动，固定首尾各阶物理状态。
     * @return 空间和时间能量梯度的变化。只有 assemble 后可用，非法方向或溢出抛异常。
     */
    Variation apply(const Variation &direction) const {
        if (!complete_ || !direction.isValid() || direction.durations.size() != count_) {
            throw std::invalid_argument("NUBS: invalid joint Hessian request");
        }

        // 隐式插值微分只需要一次正向追赶。两侧夹持控制点变化已包含在时间偏导中。
        Rows controls = Rows::Zero(count_ + Degree, Dim);
        controls.middleRows(rank, count_ - 1) = direction.points - multiply(direction.durations, 1.0, 0.0);
        solver_.template solve<false>(controls, rank);
        Eigen::VectorXd padded = Eigen::VectorXd::Zero(count_ + 2 * center);
        padded.segment(center, count_) = direction.durations;

        // 最高阶跳跃和逐段 Hamiltonian 分别给出两个块的方向导数。
        Variation output;
        output.points = multiply(direction.durations, 0.0, 1.0);
        output.durations.resize(count_);
        typename Curve::State previous = Curve::State::Zero();
        for (Index piece = 0; piece < count_; ++piece) {
            const auto polygon = controls.template middleRows<order>(piece);
            const auto &block = full_[piece];
            const typename Curve::State current = polygon.transpose() * block.highest;
            if (piece > 0) {
                output.points.row(piece - 1) += jump * (previous - current).transpose();
            }
            previous = current;
            const double spatial = (polygon.array() * block.controls.array()).sum();
            output.durations(piece) = spatial + block.times.dot(padded.template segment<2 * Degree - 1>(piece));
        }
        if (!output.isValid()) {
            throw std::runtime_error("NUBS: joint product overflow");
        }
        return output;
    }

private:
    struct Hamiltonian {
        Weights highest;
        Polygon controls;
        Eigen::Matrix<double, 2 * Degree - 1, 1> times;

        /** @brief 检查本段最高阶控制权重及时间梯度雅可比。
         * @return 所有分量有限时为真。
         */
        bool isValid() const {
            return highest.allFinite() && controls.allFinite() && times.allFinite();
        }
    };

    /** @brief 验证带矩阵作用的尺寸、输入和组合系数。
     * @param pieces 请求段数。
     * @param finite 输入是否逐项有限。
     * @param position_weight 插值权重。
     * @param jump_weight 跳跃权重。
     */
    void validate(Index pieces, bool finite, double position_weight, double jump_weight) const {
        if (count_ == 0 || pieces != count_ || !finite || !std::isfinite(position_weight)
            || !std::isfinite(jump_weight)) {
            throw std::invalid_argument("NUBS: invalid sensitivity request");
        }
    }

    /** @brief 对 Hamiltonian 各物理导数做乘积微分，累积 W 和 Z 的一行。
     * @param curve 当前生成的轨迹，物理时长以秒计。
     * @param piece 当前段号。
     * @param[in,out] jet 当前段共用跨度工作区。
     * @param head 起始夹持行的时间偏导。
     * @param tail 结束夹持行的时间偏导。
     */
    void differentiateTime(const Curve &curve, Index piece, Jet &jet, const typename Jet::BoundaryRows &head,
                           const typename Jet::BoundaryRows &tail) {
        auto &block = full_[piece];
        block.controls.setZero();
        block.times.setZero();
        for (int power = 1; power <= Degree; ++power) {
            // 中心项为负平方，两侧为交替符号的两倍内积。
            const int partner = order - power;
            const double sign = std::abs(rank - power) % 2 == 0 ? -2.0 : 2.0;
            const typename Curve::State seed = sign * curve.evaluate(piece, 0.0, partner);
            Band times;
            const Weights weights = jet.linearize(power, head, tail, times);
            block.controls.noalias() += weights * seed.transpose();
            block.times.noalias() += times * seed;
            if (power == Degree) {
                block.highest = weights;
                top_[piece] = times;
            }
        }
        if (!block.isValid()) {
            throw std::runtime_error("NUBS: invalid Hamiltonian variation");
        }
    }

    /** @brief 逐段生成局部导数，完成全部有限性检查后才发布网格尺寸。
     * @param curve 组装期间不可重新生成的有效轨迹。
     */
    template<bool Complete>
    void build(const Curve &curve) {
        complete_ = false;
        count_ = 0;
        const Index rows = curve.reducedRows();
        knots_.resize(rows);
        top_.resize(rows + 1);
        if constexpr (Complete) {
            solver_ = curve.solver_;
            full_.resize(rows + 1);
        }
        typename Jet::BoundaryRows head;
        typename Jet::BoundaryRows tail;
        curve.start_.differentiate(curve.head_, curve.padded_s_, head);
        curve.end_.differentiate(curve.tail_, curve.padded_s_, tail);

        // 内点位置取右段常数项，K 的两侧共用同一段最高阶偏导缓存。
        for (Index piece = 0; piece <= rows; ++piece) {
            Jet jet(curve.controls_, curve.padded_s_, piece);
            if (piece > 0) {
                jet.linearize(0, head, tail, knots_[piece - 1]);
            }
            if constexpr (Complete) {
                differentiateTime(curve, piece, jet, head, tail);
            } else {
                jet.linearize(Degree, head, tail, top_[piece]);
            }
            if (!top_[piece].allFinite() || (piece > 0 && !knots_[piece - 1].allFinite())) {
                throw std::runtime_error("NUBS: non-finite knot sensitivity");
            }
        }
        count_ = rows + 1;
        complete_ = Complete;
    }

    std::vector<Band> knots_;
    std::vector<Band> top_;
    std::vector<Hamiltonian> full_;
    detail::BlockThomas<Curve::width> solver_;
    Index count_ = 0;
    bool complete_ = false;
};

}  // namespace motion_planner::trajectory
