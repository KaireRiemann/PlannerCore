#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace motion_planner::trajectory::detail {

/** 固定半带宽的紧凑行存储，越过边界的列只作零填充。 */
template<int Width>
class EnergyBand {
    using Index = Eigen::Index;
    using Storage = Eigen::Matrix<double, Eigen::Dynamic, 2 * Width + 1, Eigen::RowMajor>;
    Storage data_;

public:
    /** @brief 清空旧值，保留带内存储。
     * @param rows 内部控制点数，允许单段零行。
     */
    void reset(Index rows) {
        data_.setZero(rows, Storage::ColsAtCompileTime);
    }

    /** @brief 访问带内元素，行列号均相对于已消元系统。
     * @param row 真实行号。
     * @param column 距离行号不超过半带宽的列号。
     * @return 借用的可写元素，直至下次重置。
     */
    double &at(Index row, Index column) {
        return data_(row, Width + column - row);
    }

    /** @brief 读取带内整行以构造块追赶系统。
     * @param row 真实行号。
     * @return 借用的零填充行，按列号递增，直至下次重置。
     */
    auto band(Index row) const {
        return data_.row(row);
    }

    /** @brief 对全部空间轴执行带状乘法。
     * @tparam Transpose 为真时将行贡献累积到列。
     * @param values 与带阵同高的多个右端项。
     * @return 独立结果矩阵。
     */
    template<bool Transpose, class Rows>
    Rows multiply(const Rows &values) const {
        Rows output = Rows::Zero(values.rows(), values.cols());
        for (Index row = 0; row < data_.rows(); ++row) {
            const Index end = std::min(data_.rows(), row + Width + 1);
            for (Index column = std::max<Index>(0, row - Width); column < end; ++column) {
                const double entry = data_(row, Width + column - row);
                if constexpr (Transpose) {
                    output.row(column) += entry * values.row(row);
                } else {
                    output.row(row) += entry * values.row(column);
                }
            }
        }
        return output;
    }

    /** @brief 对称 Gram 带阵原位 LDLᵀ 消元，下三角存 L，对角存 D 的倒数。
     * @throws std::runtime_error 非正主元或数值溢出时拒绝使用因子。
     */
    void factorSymmetric() {
        for (Index pivot = 0; pivot < data_.rows(); ++pivot) {
            const double diagonal = at(pivot, pivot);
            if (!(diagonal > 0.0) || !std::isfinite(diagonal) || !std::isfinite(1.0 / diagonal)) {
                throw std::runtime_error("NUBS: non-positive energy pivot");
            }
            const double inverse = 1.0 / diagonal;
            at(pivot, pivot) = inverse;

            // 逆序更新下三角，保证同一列中参与秩一更新的原系数尚未被覆盖。
            const Index end = std::min(data_.rows(), pivot + Width + 1);
            for (Index row = end - 1; row > pivot; --row) {
                const double lower = at(row, pivot) * inverse;
                for (Index column = pivot + 1; column <= row; ++column) {
                    at(row, column) -= lower * at(column, pivot);
                }
                at(row, pivot) = lower;
            }
        }
    }

    /** @brief 使用正定带状因子进行前消及回代，全部空间轴共享分解。
     * @param[in,out] values 入口是控制点右端项，出口是同形解。
     */
    template<class Rows>
    void solveSymmetric(Rows &values) const {
        for (Index pivot = 0; pivot < data_.rows(); ++pivot) {
            const Index end = std::min(data_.rows(), pivot + Width + 1);
            for (Index row = pivot + 1; row < end; ++row) {
                values.row(row) -= data_(row, Width + pivot - row) * values.row(pivot);
            }
        }

        // D 的倒数只乘一次，利用 L 的相同存储作转置回代。
        for (Index pivot = data_.rows(); pivot-- > 0;) {
            values.row(pivot) *= data_(pivot, Width);
            const Index end = std::min(data_.rows(), pivot + Width + 1);
            for (Index row = pivot + 1; row < end; ++row) {
                values.row(pivot) -= data_(row, Width + pivot - row) * values.row(row);
            }
        }
    }
};

}  // namespace motion_planner::trajectory::detail
