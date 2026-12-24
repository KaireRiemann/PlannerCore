#pragma once

#include "optimization/problem/problem.hpp"

namespace motion_planner::optimization {

/** @brief 设置原版支持的共同 PVAJ 目标，jerk 罚项也启用。
 * @return 重复使用的三维测试限值和代价尺度。
 */
template<int Degree>
Policy replayPolicy() {
    Policy policy;
    policy.speed_m_s = 2.6;
    policy.acceleration_m_s2 = 6.0;
    policy.jerk_m_s3 = 25.0;
    policy.weights.penalty = {2e4, 2e2, 2e1, 2.0};
    policy.weights.energy = Degree == 5 ? 0.02 : 0.001;
    policy.weights.time = 10.0;
    return policy;
}

/** @brief 对静态离线回放的优化副本统一收紧软限制，硬复核仍用原请求。
 * @param hard 原始世界系硬限值请求，平面法向已归一。
 * @return 预留两厘米位置余量和百分之二运动学余量的独立副本。
 */
template<int Degree>
Problem<Degree> reserveForReplay(const Problem<Degree> &hard) {
    constexpr double margin_m = 0.02;
    constexpr double ratio = 0.98;
    auto problem = hard;
    for (auto &region : problem.corridors) {
        for (auto &plane : region) {
            plane.offset_m += margin_m;
        }
    }
    problem.policy.speed_m_s *= ratio;
    problem.policy.acceleration_m_s2 *= ratio;
    problem.policy.jerk_m_s3 *= ratio;
    return problem;
}

}  // namespace motion_planner::optimization
