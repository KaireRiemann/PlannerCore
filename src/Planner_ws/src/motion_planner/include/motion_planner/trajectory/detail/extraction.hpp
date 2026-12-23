#pragma once

// Cox–de Boor 局部分裂参照 NUBSTrajectory 0618b01，见上级目录 LICENSE。
#include <Eigen/Core>
#include <array>
#include <utility>

namespace motion_planner::trajectory::detail {

/** @brief 从本段的局部夹持结点直接提取升幂基，不保存各次递推的中间矩阵。 */
template<int Degree>
class Extraction {
    static constexpr int order = Degree + 1;
    static constexpr int center = Degree;
    using Knots = std::array<double, 2 * Degree + 1>;

public:
    using Matrix = Eigen::Matrix<double, order, order>;

    /** @brief 构建以当前段左端为原点的提取矩阵，覆盖旧映射。
     * @param padded_s 两侧各补 Degree 个零的段时长（秒），有效段严格为正。
     * @param piece 原始段号，从零开始。
     */
    void build(const Eigen::VectorXd &padded_s, Eigen::Index piece) {
        // 局部累加避免从两个大绝对时刻相减。夹持结点由边界零时长表示。
        Knots knots_s{};
        const Eigen::Index origin = center + piece;
        for (int offset = 1; offset <= Degree; ++offset) {
            knots_s[center + offset] = knots_s[center + offset - 1] + padded_s(origin + offset - 1);
            knots_s[center - offset] = knots_s[center - offset + 1] - padded_s(origin - offset);
        }

        // 零次基函数在本区间恒为一，每个父多项式分裂为左右两个子项。
        map_(0, Degree) = 1.0;
        levels(knots_s, std::make_integer_sequence<int, Degree>{});
    }

    /** @brief 读取局部控制点到升幂系数的映射。
     * @return 借用当前提取矩阵，下一次 build 前有效。
     */
    const Matrix &map() const {
        return map_;
    }

private:
    /** @brief 按递增次数展开分裂，避免对每个系数重复判断循环上界。
     * @param knots_s 以左端为零点的有符号局部结点，单位秒。
     * @param indices 编译期次数偏移序列，从零开始。
     */
    template<int... Levels>
    void levels(const Knots &knots_s, std::integer_sequence<int, Levels...> indices) {
        (void)indices;
        (columns<Levels + 1>(knots_s, std::make_integer_sequence<int, Levels + 1>{}), ...);
    }

    /** @brief 依次处理当前层各父列，前一父列的结果是下一列的累加初值。
     * @param knots_s 相对结点时间，单位秒。
     * @param indices 编译期父列偏移序列。
     */
    template<int Level, int... Columns>
    void columns(const Knots &knots_s, std::integer_sequence<int, Columns...> indices) {
        (void)indices;
        (split<Level, order - Level + Columns>(knots_s), ...);
    }

    /** @brief 将一次分裂的左右项同时写入本列和前一列。
     * @param knots_s 本段结点，所有活动窗口都包含正时长的当前段。
     */
    template<int Level, int Column>
    void split(const Knots &knots_s) {
        const double inverse = 1.0 / (knots_s[Column + Level] - knots_s[Column]);
        const double right = knots_s[Column + Level] * inverse;
        const double left = -knots_s[Column] * inverse;
        const double step = knots_s[center + 1] * inverse;

        // 降幂遍历使低一阶父项在读取前不被覆盖；首列没有前一个子项。
        for (int power = Level; power >= 0; --power) {
            const double value = power < Level ? map_(power, Column) : 0.0;
            const double previous = power > 0 ? map_(power - 1, Column) : 0.0;
            if constexpr (Column == order - Level) {
                map_(power, Column - 1) = right * value - step * previous;
            } else {
                map_(power, Column - 1) += right * value - step * previous;
            }
            map_(power, Column) = left * value + step * previous;
        }
    }

    Matrix map_ = Matrix::Zero();
};

}  // namespace motion_planner::trajectory::detail
