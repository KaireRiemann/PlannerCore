#pragma once
#include "geometry/field.hpp"
#include "certification/config.hpp"
#include "optimization/solver/verified.hpp"

namespace forest {
namespace opt = motion_planner::optimization;
constexpr int degree = 7;
using Problem = opt::Problem<degree>;
enum class Mode { Hull, Sample, Field, Compact };

struct Strategy {
    ProofMode proof = ProofMode::Reference;
    bool delay = false;
};

struct Trial {
    ProofStats proof;
    opt::VerifiedResult solution;
    double solve_ms = 0;
    double verify_ms = 0;
    int field_checks = 0;
    int field_passes = 0;

    /** @brief 检查计时和最优候选的一致性。
     * @return 计时有效且存在经连续验证的轨迹时为真，仍需原图复核。
     */
    bool isValid() const {
        return proof.isValid() && solve_ms >= verify_ms && verify_ms >= 0 && solution.isValid()
            && field_checks <= solution.checks && field_passes <= field_checks;
    }
};

/** @brief 将原始半空间及静止边界转换为离线问题，压缩组仅合并一对相邻时间段。
 * @param route 世界系 CIRI 折线，单位米。
 * @param workspace 允许机体中心活动的地图闭盒，单位米。
 * @param mode 位置约束与时间网格实验组。
 * @return 自持有的问题副本，遇到无效初值抛异常。
 */
Problem prepare(const nav::Route &route, const nav::Box &workspace, Mode mode);

/** @brief 收紧软限并仅替换位置项，其余导数继续走分层凸包。
 * @param hard 冻结的硬问题，须比返回的回调长寿。
 * @param mode 初始实验组。
 * @param field 全局场，共享只读。
 * @param[in,out] report 调用方在每次试探前重置，引用在求解期间有效。
 * @return 携带串行积分回调的软问题副本，缺场时抛异常。
 */
Problem soften(const Problem &hard, Mode mode, const Field &field, opt::Breakdown &report);

/** @brief 在固定初值和相同预算下联合优化世界系内点与各段秒数。
 * @param problem 对应实验组的硬问题。
 * @param coordinates 冻结的坐标缩放，仅影响预条件。
 * @param mode 位置约束方案。
 * @param field 解绑时必须提供已冻结场，绑定时忽略。
 * @param strategy 显式指定认证路径和调度，不改变目标函数。
 * @return 计时与最佳已证候选，失败时无候选，单次调用独立。
 */
Trial solve(const Problem &problem, const opt::Coordinates &coordinates, Mode mode, const Field &field,
            Strategy strategy = {});
}
