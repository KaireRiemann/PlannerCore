#pragma once

#include <Eigen/Core>

namespace motion_planner::trajectory::detail {

/** @brief 夹持端点的物理导数到已知控制点的三角变换，尾端按反向结点顺序处理。 */
template<int Count, bool Tail>
class Boundary {
    static constexpr int degree = 2 * Count - 1;
    using Triangle = Eigen::Matrix<double, Count, Count>;
    using Index = Eigen::Index;
    static constexpr double direction = Tail ? -1.0 : 1.0;
    Triangle transform_ = Triangle::Identity();

    /** @brief 将从端点向内的偏移转为存储行号。
     * @param size 控制点或补零时长数组长度。
     * @param offset 从指定端点计的非负偏移。
     * @return 对应数组的绝对下标。
     */
    static Index index(Index size, Index offset) {
        return Tail ? size - 1 - offset : offset;
    }

public:
    /** @brief 将物理时间 Taylor 展开极化，生成端点附近的控制点。
     * @param jet 每列为同一坐标系下从零阶起的物理导数，时间单位秒。
     * @param padded_s 两侧各补 degree 个零的时长，跨过另一端时继续使用重复结点。
     * @param[in,out] controls 仅覆盖本端 Count 个控制点，按行存放。
     */
    template<class Jet, class Rows>
    void apply(const Jet &jet, const Eigen::VectorXd &padded_s, Rows &controls) {
        // 第 r 列为初等对称多项式除以次数的 r 阶下降阶乘。
        double offset_s = 0.0;
        for (int row = 1; row < Count; ++row) {
            const Index slot = index(padded_s.size(), degree + row - 1);
            offset_s += direction * padded_s(slot);
            transform_(row, 0) = 1.0;
            for (int derivative = 1; derivative <= row; ++derivative) {
                const double factor = offset_s / (degree + 1 - derivative);
                transform_(row, derivative) = transform_(row - 1, derivative)
                                           + factor * transform_(row - 1, derivative - 1);
            }
        }

        // 尾端用有符号偏移，输入速度仍按物理时间正方向给出。
        for (int row = 0; row < Count; ++row) {
            controls.row(index(controls.rows(), row)).noalias() = transform_.row(row) * jet.transpose();
        }
    }

    /** @brief 对夹持端的三角递推逐列解析微分，保持物理边界不动。
     * @param jet 从位置起的物理端点导数，每列一阶。
     * @param padded_s 两侧各补 degree 个零的时长，单位秒。
     * @param[out] blocks 按离端点的控制点距离排列，各块行是离端点的时长偏导。
     */
    template<class Jet, class Blocks>
    void differentiate(const Jet &jet, const Eigen::VectorXd &padded_s, Blocks &blocks) const {
        for (auto &block : blocks) {
            block.setZero();
        }

        // 尾端使用反向时钟，偏移及其微分同时改变符号。
        for (int slot = 0; slot < Count - 1; ++slot) {
            double offset_s = 0.0;
            Triangle tangent = Triangle::Zero();
            for (int row = 1; row < Count; ++row) {
                offset_s += direction * padded_s(index(padded_s.size(), degree + row - 1));
                const double rate = slot < row ? direction : 0.0;
                for (int rank = 1; rank <= row; ++rank) {
                    const double product = rate * transform_(row - 1, rank - 1)
                        + offset_s * tangent(row - 1, rank - 1);
                    tangent(row, rank) = tangent(row - 1, rank) + product / (degree + 1 - rank);
                }
                blocks[row].row(slot).noalias() = tangent.row(row) * jet.transpose();
            }
        }
    }

    /** @brief 固定物理时长，将已知控制点的伴随量传回端点各阶导数。
     * @param adjoint 消除内部方程后的控制点伴随量。
     * @param[out] gradient 对应物理端点的偏导，列序与输入保持一致。
     */
    template<class Jet, class Rows>
    void pullback(const Rows &adjoint, Jet &gradient) const {
        gradient.setZero();
        for (int row = 0; row < Count; ++row) {
            const auto value = adjoint.row(index(adjoint.rows(), row));
            gradient.noalias() += value.transpose() * transform_.row(row);
        }
    }
};

}  // namespace motion_planner::trajectory::detail
