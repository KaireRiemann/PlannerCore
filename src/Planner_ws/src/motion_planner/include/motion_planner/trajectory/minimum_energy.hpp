#pragma once

#include "nubs_trajectory.hpp"
#include <array>

namespace motion_planner::trajectory {

namespace detail {

/** @brief 移位 Legendre 投影，积分归一化幂基的高阶导数平方，避免 Hilbert 二次型相消。 */
template<int Derivative>
struct Legendre {
    using Weights = std::array<std::array<double, Derivative>, Derivative>;

    /** @brief 编译期生成 d^s(u^(s+k))/du^s 对各正交模态的内积。
     * @return 无量纲下三角投影权重，行号 k、列号为模态次数。
     */
    static constexpr Weights projection() {
        Weights weights{};
        double factorial = 1.0;
        for (int index = 1; index <= Derivative; ++index) {
            factorial *= index;
        }

        // 从 u^k 的零阶矩 1/(k+1) 递推更高阶矩，超过 k 后内积为零。
        for (int power = 0; power < Derivative; ++power) {
            double moment = factorial / (power + 1);
            for (int mode = 0; mode <= power; ++mode) {
                weights[power][mode] = moment;
                moment *= double(power - mode) / (power + mode + 2);
            }
            factorial *= double(Derivative + power + 1) / (power + 1);
        }
        return weights;
    }

    /** @brief 在单位区间对向量值导数平方作解析积分。
     * @param coefficients 单段按行升幂的无量纲时间多项式。
     * @return 相对于归一化时间的积分，尚未乘物理尺度 h^(1−2s)。
     */
    template<class Coefficients>
    static double square(const Coefficients &coefficients) {
        constexpr auto weights = projection();
        double sum = 0.0;
        for (int mode = 0; mode < Derivative; ++mode) {
            Eigen::Matrix<double, 1, Coefficients::ColsAtCompileTime> projected;
            projected = weights[mode][mode] * coefficients.row(Derivative + mode);
            for (int power = mode + 1; power < Derivative; ++power) {
                projected += weights[power][mode] * coefficients.row(Derivative + power);
            }
            sum += (2 * mode + 1) * projected.squaredNorm();
        }
        return sum;
    }
};

}  // namespace detail

/** @brief 计算单段在单位相位上的最小能量导数平方积分。
 * @param trajectory 已生成的只读轨迹，可并发读取。
 * @param piece 从零开始的有效段号，越界抛异常。
 * @return 单位为空间量平方，乘该段时长（秒）的负 Degree 次幂得到物理积分。
 */
template<int Dim, int Degree>
double normalizedPieceEnergy(const NUBSTrajectory<Dim, Degree> &trajectory, Eigen::Index piece) {
    constexpr int derivative = NUBSTrajectory<Dim, Degree>::derivative_order;
    const auto &block = trajectory.normalizedCoefficients().at(piece);
    return detail::Legendre<derivative>::square(block);
}

/** @brief 奇数次 p=2s−1 夹持插值的最小 s 阶导数平方积分与全输入梯度。
 * @param trajectory 已成功生成的只读轨迹，可并发读取。
 * @param[out] gradient 对内点、端点物理导数及各独立段时长的偏导，由调用方持有。
 * @return 空间量平方乘秒的 1−2s 次幂；未生成或数值溢出抛异常，输出不可用。
 */
template<int Dim, int Degree>
double minimumEnergy(const NUBSTrajectory<Dim, Degree> &trajectory,
                     typename NUBSTrajectory<Dim, Degree>::Gradient &gradient) {
    constexpr int derivative = NUBSTrajectory<Dim, Degree>::derivative_order;
    constexpr double jump_sign = derivative % 2 == 1 ? 2.0 : -2.0;
    const auto &coefficients = trajectory.normalizedCoefficients();
    const auto &times_s = trajectory.durations();
    gradient.points.resize(times_s.size() - 1, Dim);
    gradient.durations.resize(times_s.size());

    // 对各段分部积分。内点处仅最高阶导数有跳跃，时长偏导取左端 Hamiltonian。
    using State = typename NUBSTrajectory<Dim, Degree>::State;
    State previous = State::Zero();
    double energy = 0.0;
    for (Eigen::Index piece = 0; piece < times_s.size(); ++piece) {
        std::array<State, Degree + 1> jet;
        const double inverse = 1.0 / times_s(piece);
        double scale = 1.0;
        double time_factor = 1.0;
        for (int rank = 1; rank <= Degree; ++rank) {
            scale *= rank * inverse;
            time_factor *= inverse;
            jet[rank] = scale * coefficients[piece].row(rank).transpose();
        }
        energy += time_factor * normalizedPieceEnergy(trajectory, piece);

        double hamiltonian = -jet[derivative].squaredNorm();
        for (int rank = 1; rank < derivative; ++rank) {
            const double sign = (derivative - rank) % 2 == 1 ? 2.0 : -2.0;
            hamiltonian += sign * jet[rank].dot(jet[2 * derivative - rank]);
        }
        gradient.durations(piece) = hamiltonian;
        if (piece > 0) {
            gradient.points.row(piece - 1) = jump_sign * (previous - jet[Degree]).transpose();
        }
        previous = jet[Degree];
    }

    // 两端留下方向相反的边界项，尾端在归一化时间一处求值。
    const Eigen::Index last = times_s.size() - 1;
    for (int rank = 0; rank < derivative; ++rank) {
        const double sign = rank % 2 == 0 ? jump_sign : -jump_sign;
        gradient.head.col(rank) = -sign * trajectory.evaluate(0, 0.0, Degree - rank);
        gradient.tail.col(rank) = sign * trajectory.evaluate(last, 1.0, Degree - rank);
    }
    if (!std::isfinite(energy) || !gradient.isValid()) {
        throw std::runtime_error("NUBS: non-finite energy or gradient");
    }
    return energy;
}

}  // namespace motion_planner::trajectory
