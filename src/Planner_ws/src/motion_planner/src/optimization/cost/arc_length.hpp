#pragma once

#include "optimization/problem/problem.hpp"

namespace motion_planner::optimization {

/** @brief 构造正则化弧长被积函数，复用常规积分的时长偏导与一次伴随回传。
 * @param cost_per_m 每米代价，非负有限。
 * @param scale_m_s 参考速度（米每秒），正有限。仅决定零速处的数值平滑尺度。
 * @return 可重入的值捕获泛函，输入非法时抛出参数异常。固定相位的积分测度由调用方处理。
 */
inline Functional arcLength(double cost_per_m, double scale_m_s) {
    if (!(cost_per_m >= 0 && scale_m_s > 0) || !std::isfinite(cost_per_m) || !std::isfinite(scale_m_s)) {
        throw std::invalid_argument("invalid arc length scaling");
    }
    const double smoothing_m_s = std::max(std::numeric_limits<double>::min(),
        scale_m_s * std::sqrt(std::numeric_limits<double>::epsilon()));

    // 速度范数减去常量使静止段代价为零，停止点速度偏导也为零。
    return [cost_per_m, smoothing_m_s](const Sample &sample) {
        const auto &velocity_m_s = sample.state[Velocity];
        const double speed_m_s = std::hypot(velocity_m_s.norm(), smoothing_m_s);
        Differential term;
        term.cost = cost_per_m * (speed_m_s - smoothing_m_s);
        term.state[Velocity] = cost_per_m * (velocity_m_s / speed_m_s);
        return term;
    };
}

}  // namespace motion_planner::optimization
