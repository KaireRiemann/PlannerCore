#pragma once

#include "optimization/problem/problem.hpp"

namespace motion_planner::optimization {

/** 按层连续存储归一化幂基到各级 Bernstein 导数控制点的常量算子。 */
struct Operators {
    std::vector<Eigen::MatrixXd> tree;

    /** @brief 构造半分算子，物理时间因子留给每段评价。
     * @param degree 已校验的样条次数。
     * @param rank 物理导数阶次。
     * @param depth 已校验的固定叶深度。
     */
    Operators(int degree, int rank, int depth) {
        const int count = degree - rank + 1;
        const int leaves = 1 << depth;
        tree.resize(2 * leaves - 1, Eigen::MatrixXd::Zero(count, count));

        // 第 j 列对应幂次 j+rank，先求导再乘 C(i,j)/C(count-1,j)。
        for (int row = 0; row < count; ++row) {
            double ratio = 1.0;
            for (int col = 0; col <= row; ++col) {
                double factor = ratio;
                for (int step = 1; step <= rank; ++step) {
                    factor *= col + step;
                }
                tree.front()(row, col) = factor;
                if (col < row) {
                    ratio *= double(row - col) / (count - 1 - col);
                }
            }
        }

        // de Casteljau 三角形的两条边分别给出左右子段。
        for (int node = 0; node < leaves - 1; ++node) {
            Eigen::MatrixXd work = tree[node];
            for (int level = 0; level < count; ++level) {
                const int end = count - level - 1;
                tree[2 * node + 1].row(level) = work.row(0);
                tree[2 * node + 2].row(end) = work.row(end);
                for (int row = 0; row < end; ++row) {
                    work.row(row) = (0.5 * (work.row(row) + work.row(row + 1))).eval();
                }
            }
        }
    }
};

/** 多个支撑段共享的原生控制点缓存，只作零贡献筛选。 */
template<int Degree>
class NativeBounds {
    using Curve = typename Problem<Degree>::Curve;
    using Rows = typename Curve::Rows;
    std::array<Rows, RankCount> controls_;
    std::array<Eigen::VectorXd, RankCount> squared_;
    Eigen::VectorXd padded_s_;

public:
    /** @brief 从夹持非均匀结点逐阶构造物理导数控制点。
     * @param curve 当前生成成功的曲线，仅读取，实例不可并发更新。
     */
    void refresh(const Curve &curve) {
        controls_[Position] = curve.controls();
        padded_s_.setZero(curve.durations().size() + 2 * Degree);
        padded_s_.segment(Degree, curve.durations().size()) = curve.durations();

        // 使用局部正时长之和，避免远端大时间戳相减。
        for (int rank = Velocity; rank < RankCount; ++rank) {
            const Rows &previous = controls_[rank - 1];
            Rows &next = controls_[rank];
            next.resize(previous.rows() - 1, Vector::RowsAtCompileTime);
            const int count = Degree + 1 - rank;
            for (Index row = 0; row < next.rows(); ++row) {
                const double span_s = padded_s_.segment(row + rank, count).sum();
                next.row(row) = (count / span_s) * (previous.row(row + 1) - previous.row(row));
            }
            squared_[rank] = next.rowwise().squaredNorm();
        }
    }

    /** @brief 获取整段指定约束的保守残差上界。
     * @param piece 零起始段号。
     * @param rank 位置或物理导数阶次。
     * @param plane 位置时使用的世界系半空间。
     * @param policy 当前代价尺度和余量。
     * @return 位置为归一化距离，其余为物理导数平方残差。
     */
    double maximum(Index piece, int rank, const Plane &plane, const Policy &policy) const {
        const int count = Degree + 1 - rank;
        if (rank != Position) {
            return squared_[rank].segment(piece, count).maxCoeff() - policy.limitsSquared()[rank];
        }
        const auto local = controls_[Position].middleRows(piece, count);
        const double distance_m = (local * plane.normal).maxCoeff() + plane.offset_m;
        return (distance_m + policy.soft_margin_m) / policy.position_scale_m;
    }
};

}  // namespace motion_planner::optimization
