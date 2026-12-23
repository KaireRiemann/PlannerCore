#pragma once

// 共享窗口的结点移动递推改写自 NUBSTrajectory 0618b01，见上级目录 LICENSE。
#include <Eigen/Core>
#include <array>
#include <vector>

namespace motion_planner::trajectory::detail {

/** @brief 两次有向扫描计算所有段界面共享控制点的物理速度，避免逐段反传提取矩阵。 */
template<int Dim, int Degree>
class InterfaceMotion {
    using Index = Eigen::Index;
    using Row = Eigen::Matrix<double, 1, Dim>;
    using Window = Eigen::Matrix<double, Degree, Dim>;
    std::vector<Row> differences_;
    std::vector<Row> sums_;
    std::vector<Window> velocities_;

public:
    /** @brief 按段重建结点移动速度，单段没有共享界面。
     * @param controls 按行排列的 M+Degree 个控制点。
     * @param padded_s 两侧各补 Degree 个零的实际时长，单位秒。
     */
    template<class Rows>
    void build(const Rows &controls, const Eigen::VectorXd &padded_s) {
        const Index pieces = controls.rows() - Degree;
        velocities_.resize(pieces - 1);
        if (pieces == 1) {
            return;
        }

        // 一阶差商等于导数控制点除以次数；正宽窗口至少包含一个真实段。
        differences_.resize(controls.rows() - 1);
        sums_.assign(controls.rows(), Row::Zero());
        for (Index index = 0; index < controls.rows() - 1; ++index) {
            const double width_s = padded_s.template segment<Degree>(index + 1).sum();
            differences_[index] = (controls.row(index + 1) - controls.row(index)) / width_s;
        }

        // 每个共享控制点依赖左右两侧的结点，分别按离开支撑窗口的顺序累加。
        scanRight(pieces, padded_s);
        scanLeft(pieces, padded_s);
    }

    /** @brief 读取一个界面两侧共享的 Degree 行速度。
     * @param piece 左段号，须在 [0,M−2] 内。
     * @return 借用至下次 build，量纲为空间单位每秒。
     */
    const Window &at(Index piece) const {
        return velocities_[piece];
    }

private:
    /** @brief 从尾向首依次省略右侧结点，以后缀宽度递推极化导数。
     * @param pieces 至少两段。
     * @param padded_s 两侧补零的物理时长（秒）。
     */
    void scanRight(Index pieces, const Eigen::VectorXd &padded_s) {
        // 夹持尾端的重复结点产生相同差商，按重复次数一次计入。
        for (Index index = pieces; index < pieces + Degree - 1; ++index) {
            sums_[index] = (index - pieces + 1) * differences_[index - 1];
        }
        for (Index piece = pieces - 2; piece >= 0; --piece) {
            const Index knot = Degree + piece + 1;
            std::array<double, Degree> widths_s{};
            double suffix_s = 0.0;
            for (int offset = Degree - 1; offset > 0; --offset) {
                suffix_s += padded_s(piece + 1 + offset);
                widths_s[offset] = suffix_s;
            }

            // 第一个共享点直接用差商，随后逐个将当前省略位置移入窗口。
            Row value = differences_[piece];
            double distance_s = 0.0;
            for (int offset = 0; offset < Degree; ++offset) {
                const Index index = piece + 1 + offset;
                if (offset > 0) {
                    distance_s += padded_s(knot + offset - 1);
                    const Row &base = differences_[index - 1];
                    value = base + (distance_s / widths_s[offset]) * (base - value);
                }
                sums_[index] += value;
                velocities_[piece].row(offset) = sums_[index];
            }
        }
    }

    /** @brief 从首向尾合并左侧结点的贡献，逐行清除已滑出支撑的累积量。
     * @param pieces 至少两段。
     * @param padded_s 两侧补零的物理时长（秒）。
     */
    void scanLeft(Index pieces, const Eigen::VectorXd &padded_s) {
        for (int index = 1; index < Degree; ++index) {
            sums_[index] = (Degree - index) * differences_[index];
        }

        // 最右共享点没有左侧贡献，首界面仅含重复端点的初值。
        for (Index piece = 0; piece < pieces - 1; ++piece) {
            const Index knot = Degree + piece;
            sums_[knot].setZero();
            if (piece > 0) {
                accumulateLeft(piece, padded_s);
            }
            for (int offset = 0; offset < Degree - 1; ++offset) {
                velocities_[piece].row(offset) += sums_[piece + 1 + offset];
            }
        }
    }

    /** @brief 省略当前界面前一个结点，用前缀跨度更新其影响范围内的共享点。
     * @param piece 非首段的左段号。
     * @param padded_s 两侧补零的物理时长（秒）。
     */
    void accumulateLeft(Index piece, const Eigen::VectorXd &padded_s) {
        const Index knot = Degree + piece;
        std::array<double, Degree> widths_s{};
        double prefix_s = 0.0;
        for (int offset = 0; offset < Degree - 1; ++offset) {
            prefix_s += padded_s(knot + offset);
            widths_s[offset] = prefix_s;
        }

        // 与右扫描镜像，起始点已知，剩余 Degree−2 项由相邻差商递推。
        Row value = differences_[knot - 1];
        sums_[knot - 1] += value;
        double distance_s = 0.0;
        for (int offset = Degree - 3; offset >= 0; --offset) {
            const Index index = piece + 1 + offset;
            distance_s += padded_s(index + 1);
            const Row &base = differences_[index];
            value = base + (distance_s / widths_s[offset + 1]) * (base - value);
            sums_[index] += value;
        }
    }
};

}  // namespace motion_planner::trajectory::detail
