#pragma once
#include "core/solve.hpp"

namespace forest {
struct Handoff {
    Problem problem;
    opt::Variables continuation;
    bool merged_short_piece = false;
    bool retimed = false;

    /** @brief 验证热启动与冷启动有同一端点、网格大小和合法时长。
     * @return 两个种子均能由固定坐标解码时为真。
     */
    bool isValid() const {
        const auto minimum_s = opt::SolveOptions{}.minimum_s;
        return problem.isValid() && continuation.isValid() &&
            problem.guide.durations_s.size() == continuation.durations_s.size() &&
            problem.guide.durations_s.minCoeff() > minimum_s &&
            continuation.durations_s.minCoeff() > minimum_s;
    }
};

/** @brief 在旧轨的物理执行时刻切片，构建同一非零 PVAJ 边界下的两种决策。
 * @param source 无事件的冻结工作区问题。所有段共享同一工作区。
 * @param state 上一帧已交付的世界系物理内点和正时长。
 * @param elapsed_s 距上次接管的已执行秒数，须在轨迹内部。
 * @return 余段问题和热启动，无剩余合法时域、非法输入时为空，旧证书不随曲线转移。
 */
std::optional<Handoff> cut(const Problem &source, const opt::Variables &state, double elapsed_s);

/** @brief 计算重生成轨迹与指定首端的逐阶范数差。
 * @param problem 冻结硬约束问题与要求接管的世界系 PVAJ。
 * @param state 已验证物理变量。
 * @return 位置到 jerk 的范数误差，依次为米、米每秒、米每秒平方和米每秒立方。
 */
opt::Scales seamError(const Problem &problem, const opt::Variables &state);
}
