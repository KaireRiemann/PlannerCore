#pragma once
#include "geometry/field.hpp"
#include "certification/config.hpp"
#include "optimization/solver/verified.hpp"

namespace forest {
namespace opt = motion_planner::optimization;
constexpr int degree = 7;
using Problem = opt::Problem<degree>;
enum class Mode { Hull, Sample, Field, Compact };

enum class Metric { Scalar, Coupled, Outer, Analytic, Woodbury };

struct Strategy {
    ProofMode proof = ProofMode::Reference;
    bool delay = false;
    Metric metric = Metric::Scalar;
    bool trust = false;
    bool stable_exit = true;
    int evaluations = opt::Budget{}.evaluations;

    /** @brief 限定可重放的二阶模式。
     * @return 度量与证明枚举均由实验表支持时为真。
     */
    bool isValid() const {
        const bool supported = proof == ProofMode::Reference || proof == ProofMode::Hierarchy
            || proof == ProofMode::Reuse;
        return supported && evaluations > 0 && (metric == Metric::Scalar || metric == Metric::Coupled
            || metric == Metric::Outer || metric == Metric::Analytic || metric == Metric::Woodbury);
    }
};

struct TrustStats {
    double radius = 1;
    int rejects = 0;
    int shrinks = 0;
    int expands = 0;

    /** @brief 核对无量纲信赖半径及工作量。
     * @return 半径有限且非负，计数合法时为真。
     */
    bool isValid() const {
        return std::isfinite(radius) && radius >= 0 && rejects >= 0 && shrinks >= 0 && expands >= 0;
    }
};

struct ActiveSet {
    std::optional<opt::Sample> deepest;
    std::vector<opt::Sample> regions;
    double local_peak = 0;
    bool multi = false;

    /** @brief 清除上一试探的记录，保留向量容量和显式采样模式。 */
    void reset() {
        deepest.reset();
        regions.clear();
        local_peak = 0;
    }

    /** @brief 核对有序激活区间的局部峰值。
     * @return 有效有限且仅在多区间模式中缓存采样时为真。
     */
    bool isValid() const {
        return std::isfinite(local_peak) && local_peak >= 0 && (multi || regions.empty())
            && (!deepest || deepest->isValid());
    }

    /** @brief 每个连续正罚区间在每个多项式段内选一个最深点，避免重复计入相邻采样。
     * @param point 世界系采样与相对时刻。
     * @param cost 未乘时间测度的非负代价。
     */
    void observe(const opt::Sample &point, double cost) {
        if (cost <= 0) {
            local_peak = 0;
            return;
        }
        if (local_peak == 0 || regions.back().piece != point.piece) {
            regions.push_back(point);
            local_peak = cost;
        } else if (cost > local_peak) {
            regions.back() = point;
            local_peak = cost;
        }
    }
};

struct CurvatureStats {
    int active = 0;
    int updates = 0;
    int max_rank = 0;
    int multi_updates = 0;
    int fallback = 0;
    double elapsed_ms = 0;

    /** @brief 核对激活点和正曲率校正数。
     * @return 各接受步至多接受一次谱校正，耗时非负。
     */
    bool isValid() const {
        return updates >= 0 && fallback >= 0 && updates + fallback <= active && elapsed_ms >= 0;
    }
};

struct Trial {
    TrustStats trust;
    ProofStats proof;
    CurvatureStats curvature;
    opt::VerifiedResult solution;
    double solve_ms = 0;
    double verify_ms = 0;
    int field_checks = 0;
    int field_passes = 0;

    /** @brief 检查计时和最优候选的一致性。
     * @return 计时有效且存在经连续验证的轨迹时为真，仍需原图复核。
     */
    bool isValid() const {
        return trust.isValid() && proof.isValid() && curvature.isValid() && solve_ms >= verify_ms && verify_ms >= 0 && solution.isValid()
            && field_checks <= solution.checks && field_passes <= field_checks;
    }
};

/** @brief 仅以折线和世界边界构造等段数解绑问题，不依赖 CIRI 结果。
 * @param guide_m 已检米制世界系折线。
 * @param workspace 机体中心工作区闭盒。
 * @return 含初始内点和时长的硬问题，非法折线抛异常。
 */
Problem freeProblem(const nav::Path &guide_m, const nav::Box &workspace);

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
 * @param[out] active 可空非拥有指针，非空时须覆盖整个求解，记录最深激活采样。
 * @return 携带串行积分回调的软问题副本，缺场时抛异常。
 */
Problem soften(const Problem &hard, Mode mode, const Field &field, opt::Breakdown &report,
               ActiveSet *active = nullptr);

/** @brief 在固定初值和相同预算下联合优化世界系内点与各段秒数。
 * @param problem 对应实验组的硬问题。
 * @param coordinates 冻结的坐标缩放，仅影响预条件。
 * @param mode 位置约束方案。
 * @param field 解绑时必须提供已冻结场，绑定时忽略。
 * @param strategy 显式指定认证路径和调度，不改变目标函数。
 * @param initial_state 同网格的米制内点与秒制时长，仅改变起始决策，空时从公共引导开始。
 * @return 计时与最佳已证候选，失败时无候选，单次调用独立。
 */
Trial solve(const Problem &problem, const opt::Coordinates &coordinates, Mode mode, const Field &field,
            Strategy strategy = {}, const std::optional<opt::Variables> &initial_state = std::nullopt);
}
