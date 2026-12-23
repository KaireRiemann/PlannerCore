#pragma once

// 块 LDU 分解改写自 KaireRiemann 的 NUBSTrajectory 0618b01，见上级目录 LICENSE。
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace motion_planner::trajectory::detail {

/** @brief 内部标量带阵按半带宽分块，同一分解处理全部空间轴和转置系统。 */
template<int Width>
class BlockThomas {
    static_assert(Width > 0);
    using Matrix = Eigen::Matrix<double, Width, Width>;

    struct Block {
        Matrix lower = Matrix::Zero();
        Matrix diagonal = Matrix::Identity();
        Matrix upper = Matrix::Zero();

        /** @brief 检查消元过程中是否溢出。
         * @return 三个块均有限时为真。
         */
        bool isValid() const {
            return lower.allFinite() && diagonal.allFinite() && upper.allFinite();
        }
    };

    std::vector<Block> blocks_;
    Eigen::Index rows_ = 0;

public:
    /** @brief 开始组装，末块补独立单位行，所有旧因子失效。
     * @param rows 内部点个数，非负。
     */
    void reset(Eigen::Index rows) {
        rows_ = rows;
        blocks_.assign((rows + Width - 1) / Width, Block{});
    }

    /** @brief 写入真实内点行，忽略已移入右端项的边界列。
     * @param row 从零开始的内部行号，须小于真实行数。
     * @param first_column 首个权重对应的内部列号，可为负数。
     * @param weights 依列递增的非零带，跨度不得超出上下各 Width 列。
     */
    template<class Weights>
    void setRow(Eigen::Index row, Eigen::Index first_column, const Weights &weights) {
        const Eigen::Index group = row / Width;
        auto &block = blocks_[group];
        for (Eigen::Index index = 0; index < weights.size(); ++index) {
            const Eigen::Index column = first_column + index;
            if (column < 0 || column >= rows_) {
                continue;
            }
            const Eigen::Index offset = column / Width - group;
            Matrix &target = offset == 0 ? block.diagonal : neighbor(block, offset);
            target(row % Width, column % Width) = weights(index);
        }
    }

    /** @brief 原位保留单位下三角因子、Schur 逆块及单位上三角因子。
     * @throws std::runtime_error 主块奇异或消元产生非有限数时拒绝后续求解。
     */
    void factor() {
        for (std::size_t index = 0; index < blocks_.size(); ++index) {
            // 用前一行已经归一化的上块消去下块，先形成 Schur 补再覆盖原下块。
            Block &block = blocks_[index];
            if (index > 0) {
                const Block &previous = blocks_[index - 1];
                block.diagonal.noalias() -= block.lower * previous.upper;
                block.lower = (block.lower * previous.diagonal).eval();
            }

            // 常用小块直接求逆，大块由带主元的 LU 求逆，不构造全局逆矩阵。
            if constexpr (Width <= 3) {
                if (!(block.diagonal.determinant() > 0.0)) {
                    throw std::runtime_error("NUBS: singular Schur block");
                }
                block.diagonal = block.diagonal.inverse().eval();
            } else {
                const Eigen::FullPivLU<Matrix> decomposition(block.diagonal);
                if (!decomposition.isInvertible()) {
                    throw std::runtime_error("NUBS: rank deficient Schur block");
                }
                block.diagonal = decomposition.inverse();
            }
            block.upper = (block.diagonal * block.upper).eval();
            if (!block.isValid()) {
                throw std::runtime_error("NUBS: non-finite factors");
            }
        }
    }

    /** @brief 在真实内点子区间上原位追赶，转置求解交换上下块并转置因子。
     * @tparam Transpose 为真时解伴随系统，否则解正向系统。
     * @param[in,out] values 行为控制点、列为空间轴，入口为右端项，返回为解。
     * @param start 首个内点所在行，之后至少有 rows_ 行；须先成功分解。
     */
    template<bool Transpose, class Values>
    void solve(Values &values, Eigen::Index start) const {
        using Rhs = Eigen::Matrix<double, Width, Values::ColsAtCompileTime>;
        if (rows_ == 0) {
            return;
        }

        // 仅末块在局部补零，不借用相邻端点的存储。
        const Eigen::Index last = blocks_.size() - 1;
        const Eigen::Index count = rows_ - last * Width;
        auto tail = values.middleRows(start + last * Width, count);
        Rhs padded = Rhs::Zero();
        padded.topRows(count) = tail;
        for (Eigen::Index group = 1; group <= last; ++group) {
            const auto previous = values.template middleRows<Width>(start + (group - 1) * Width);
            const Matrix &lower = Transpose ? blocks_[group - 1].upper : blocks_[group].lower;
            if (group == last) {
                padded.noalias() -= orient<Transpose>(lower) * previous;
            } else {
                auto current = values.template middleRows<Width>(start + group * Width);
                current.noalias() -= orient<Transpose>(lower) * previous;
            }
        }

        // 合并对角求解和回代，每次先完整求出当前块再写回右端项。
        Rhs next = orient<Transpose>(blocks_.back().diagonal) * padded;
        tail = next.topRows(count);
        for (Eigen::Index group = last; group-- > 0;) {
            auto current = values.template middleRows<Width>(start + group * Width);
            const Matrix &upper = Transpose ? blocks_[group + 1].lower : blocks_[group].upper;
            const Rhs result = orient<Transpose>(blocks_[group].diagonal) * current
                             - orient<Transpose>(upper) * next;
            current = result;
            next = result;
        }
    }

private:
    /** @brief 选择紧邻主块的存储。
     * @param[in,out] block 当前行块，引用在下一次 reset 前有效。
     * @param offset 相邻列块相对当前行块的偏移，仅取正负一。
     * @return 借用相应的下块或上块。
     */
    static Matrix &neighbor(Block &block, Eigen::Index offset) {
        return offset < 0 ? block.lower : block.upper;
    }

    /** @brief 选择因子的读取方向，不复制矩阵。
     * @param matrix 只读因子，须覆盖表达式求值期。
     * @return 原矩阵引用或借用其存储的转置表达式。
     */
    template<bool Transpose>
    static decltype(auto) orient(const Matrix &matrix) {
        if constexpr (Transpose) {
            return matrix.transpose();
        } else {
            return (matrix);
        }
    }
};

}  // namespace motion_planner::trajectory::detail
