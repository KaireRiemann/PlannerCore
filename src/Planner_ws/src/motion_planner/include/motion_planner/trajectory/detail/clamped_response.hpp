#pragma once

#include <Eigen/Core>
#include <cmath>
#include <stdexcept>

namespace motion_planner::trajectory::detail {

/** @brief 同时计算核两端的低次整数幂，避免每个结点调用两次通用长双精度幂函数。
 * @param position 从扫描起点量起的归一化位置。
 * @param remaining 从扫描终点反向累计的归一化距离。
 * @param power 核中的正整数指数。
 * @param[out] left 起点距离幂。
 * @param[out] right 终点距离幂。
 */
inline void kernelPowers(long double position, long double remaining, int power,
                         long double &left, long double &right) {
    left = position;
    right = remaining;
    for (int exponent = 1; exponent < power; ++exponent) {
        left *= position;
        right *= remaining;
    }
}

/** @brief 将前缀受力矩的距离原点向前平移，降幂写回避免污染尚需使用的低阶矩。
 * @param[in,out] moments 对某一固定核项的零至最高阶距离矩，各列为空间轴。
 * @param highest 该核项的非负距离幂次。
 * @param step 单位总时长下的非负结点间隔。
 */
template<class Moments>
void advanceMoments(Moments &moments, int highest, long double step) {
    for (int power = highest; power > 0; --power) {
        long double coefficient = 1.0L;
        for (int offset = 1; offset <= power; ++offset) {
            coefficient *= step * (power - offset + 1) / offset;
            moments.row(power) += coefficient * moments.row(power - offset);
        }
    }
}

/** @brief 在带阵因条件数过大失效时，双向扫描夹持 Green 核，求原始无阻尼能量的逆作用。
 * @tparam Rank 最小能量的物理导数阶。
 * @param times_s 生成成功的严格正段时长快照。
 * @param load 每行一个世界系内点梯度，尺寸已校验。
 * @param weight 严格正的能量权重，不允许额外的位置阻尼。
 * @return 两端零变分条件下的内点响应，输出溢出时抛异常。
 */
template<int Rank, class Rows>
Rows clampedResponse(const Eigen::VectorXd &times_s, const Rows &load, double weight) {
    constexpr int dimension = Rows::ColsAtCompileTime;
    using Moments = Eigen::Matrix<long double, Rank, dimension>;
    const long double total_s = times_s.cast<long double>().sum();
    long double scale = std::pow(total_s, 2 * Rank - 1) / (2.0L * weight);
    for (int term = 1; term < Rank; ++term) {
        scale /= term * term;
    }
    Eigen::Matrix<long double, Eigen::Dynamic, dimension> result(load.rows(), dimension);
    result.setZero();

    // 两侧分别累加，末段很短时避免从 1 减掉接近 1 的结点时刻。
    using Distance = Eigen::Matrix<long double, Eigen::Dynamic, 1>;
    Distance prefix(load.rows());
    Distance suffix(load.rows());
    long double elapsed = 0.0L;
    long double remaining = 0.0L;
    for (Eigen::Index index = 0; index < load.rows(); ++index) {
        const Eigen::Index opposite = load.rows() - index - 1;
        elapsed += times_s(index);
        remaining += times_s(opposite + 1);
        prefix(index) = elapsed / total_s;
        suffix(opposite) = remaining / total_s;
    }

    // 对 x≤y，按 [x(1-y)]^(s+j) (y-x)^(s-1-j) 分离变量。
    // 正向包括对角，镜像反向只计算另一半，避免重复计入结点自身。
    long double choose = 1.0L;
    for (int term = 0; term < Rank; ++term) {
        const int power = Rank + term;
        const int highest = Rank - 1 - term;
        const long double gain = scale * choose / power;
        for (bool reverse : {false, true}) {
            Moments moments = Moments::Zero();
            const auto &position = reverse ? suffix : prefix;
            const auto &distance = reverse ? prefix : suffix;
            for (Eigen::Index index = 0; index < load.rows(); ++index) {
                const Eigen::Index row = reverse ? load.rows() - index - 1 : index;
                const long double step = times_s(reverse ? row + 1 : row) / total_s;
                long double left;
                long double right;
                kernelPowers(position(row), distance(row), power, left, right);
                advanceMoments(moments, highest, step);
                const auto force = (left * load.row(row).template cast<long double>()).eval();
                if (!reverse) {
                    moments.row(0) += force;
                }
                result.row(row) += (gain * right) * moments.row(highest);
                if (reverse) {
                    moments.row(0) += force;
                }
            }
        }
        choose *= static_cast<long double>(Rank - 1 - term) / (term + 1);
    }
    Rows response = result.template cast<double>();
    if (!response.allFinite()) {
        throw std::runtime_error("NUBS: non-finite clamped response");
    }
    return response;
}

}  // namespace motion_planner::trajectory::detail
