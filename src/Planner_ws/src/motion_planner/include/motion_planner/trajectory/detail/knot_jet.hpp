#pragma once

#include <Eigen/Core>
#include <array>
#include <cmath>

namespace motion_planner::trajectory::detail {

/** 单段左端物理导数的局部微分。段号按真实时长计，补零结点不是自由变量。 */
template<int Dim, int Degree>
class KnotJet {
    static constexpr int order = Degree + 1;
    static constexpr int center = Degree - 1;
    static constexpr int boundary = order / 2;
    using Index = Eigen::Index;
    using Vector = Eigen::Matrix<double, Dim, 1>;
    using Scalars = Eigen::Matrix<double, order, 1>;
    using Triangle = Eigen::Matrix<double, order, order>;
    using Polygon = Eigen::Matrix<double, order, Dim>;
    using Differences = Eigen::Matrix<double, 2 * Degree, Dim>;

    std::array<Polygon, order> levels_;
    Triangle inverse_;
    Triangle fraction_;
    Index piece_;
    Index count_;

public:
    using Band = Eigen::Matrix<double, 2 * Degree - 1, Dim>;
    using BoundaryRows = std::array<Eigen::Matrix<double, boundary, Dim>, boundary>;

    /** @brief 缓存本段所有差商与插值共用的结点区间倒数。
     * @param controls 完整控制点，包含两端夹持行，仅读取当前窗口。
     * @param padded_s 两端各补 Degree 个零的段时长（秒）。
     * @param piece 已生成曲线内的零起段号。
     */
    template<class Rows>
    KnotJet(const Rows &controls, const Eigen::VectorXd &padded_s, Index piece)
        : piece_(piece), count_(controls.rows() - Degree) {
        levels_.front() = controls.template middleRows<order>(piece);
        Scalars left_s;
        Scalars right_s;
        left_s(Degree) = 0.0;
        right_s(0) = 0.0;
        for (int offset = 1; offset <= Degree; ++offset) {
            left_s(Degree - offset) = left_s(Degree - offset + 1) + padded_s(piece + Degree - offset);
            right_s(offset) = right_s(offset - 1) + padded_s(piece + Degree + offset - 1);
        }

        // 所有活动跨度包含本段，避免相邻大时间戳作差。
        for (int level = 1; level <= Degree; ++level) {
            for (int column = level; column <= Degree; ++column) {
                const double width_s = left_s(column) + right_s(column - level + 1);
                inverse_(level, column) = 1.0 / width_s;
                fraction_(level, column) = left_s(column) / width_s;
            }
        }
    }

    /** @brief 先做 rank 层物理差商，再用 de Boor 插值到本段左端。
     * @param rank 物理导数阶，范围从零至 Degree。
     * @param head 首端各夹持控制点关于正向段时长的偏导。
     * @param tail 尾端各夹持控制点关于反向排列的段时长的偏导。
     * @param[out] times 固定自由控制点的时间偏导，中心行对应本段。
     * @return 关于局部全部控制点的标量权重，所有空间轴共享。
     */
    Scalars linearize(int rank, const BoundaryRows &head, const BoundaryRows &tail, Band &times) {
        for (int level = 1; level <= Degree; ++level) {
            const auto &previous = levels_[level - 1];
            for (int column = level; column <= Degree; ++column) {
                const auto left = previous.row(column - 1);
                const auto difference = previous.row(column) - left;
                if (level <= rank) {
                    levels_[level].row(column) = ((order - level) * inverse_(level, column)) * difference;
                } else {
                    levels_[level].row(column) = left + fraction_(level, column) * difference;
                }
            }
        }

        // 标量伴随在三角表内反向累加，通过区间差分一次展开所有时长列。
        Differences changes = Differences::Zero();
        Scalars weights = Scalars::Zero();
        weights(Degree) = 1.0;
        for (int level = Degree; level > 0; --level) {
            for (int column = level; column <= Degree; ++column) {
                propagate(level, column, level <= rank, weights, changes);
            }
        }
        times.row(0) = changes.row(0);
        for (int row = 1; row < times.rows(); ++row) {
            times.row(row) = times.row(row - 1) + changes.row(row);
        }
        addBoundary(head, tail, weights, times);
        return weights;
    }

private:
    /** @brief 把一个三角表节点的敏感度分解到两个子节点及跨度左右的时长区间。
     * @param level 从一起的当前层号。
     * @param column 右侧控制点的局部列号。
     * @param derivative 是否处理物理差商。
     * @param[in,out] weights 当前层向上一层的标量权重，按升列覆盖。
     * @param[in,out] changes 时长区间差分表，末行为右开哨兵。
     */
    void propagate(int level, int column, bool derivative, Scalars &weights, Differences &changes) const {
        const double seed = weights(column);
        const double scaled = seed * inverse_(level, column);
        const int begin = center + column - Degree;
        const int end = center + column - level + 1;
        if (derivative) {
            const auto rate = scaled * levels_[level].row(column);
            changes.row(begin) -= rate;
            changes.row(end) += rate;
            weights(column) = scaled * (order - level);
            weights(column - 1) -= weights(column);
            return;
        }

        // 插值比例为左跨度除以总跨度，左侧时长额外贡献分子导数。
        const auto &previous = levels_[level - 1];
        const Vector delta = scaled * (previous.row(column) - previous.row(column - 1)).transpose();
        const double fraction = fraction_(level, column);
        changes.row(begin) += (1.0 - fraction) * delta.transpose();
        changes.row(center) -= delta.transpose();
        changes.row(end) += fraction * delta.transpose();
        weights(column - 1) += (1.0 - fraction) * seed;
        weights(column) = fraction * seed;
    }

    /** @brief 将夹持控制点的时间依赖加到局部带内，短网格两端可同时贡献。
     * @param head 按距首端的控制点数排列的边界偏导。
     * @param tail 按距尾端的控制点数排列的边界偏导。
     * @param weights 局部标量控制点权重。
     * @param[in,out] times 局部物理时长偏导，各行对应独立段。
     */
    void addBoundary(const BoundaryRows &head, const BoundaryRows &tail,
                     const Scalars &weights, Band &times) const {
        for (Index column = 0; column + piece_ < boundary; ++column) {
            const Index row = piece_ + column;
            for (Index offset = 0; offset < row && offset < count_; ++offset) {
                times.row(center + offset - piece_) += weights(column) * head[row].row(offset);
            }
        }
        const Index last = count_ - 1 - piece_;
        for (Index column = 0; column + last < boundary; ++column) {
            const Index row = last + column;
            for (Index offset = 0; offset < row && offset < count_; ++offset) {
                times.row(center + last - offset) += weights(Degree - column) * tail[row].row(offset);
            }
        }
    }
};

}  // namespace motion_planner::trajectory::detail
