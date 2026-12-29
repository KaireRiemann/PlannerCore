#pragma once

#include "optimization/cost/objective.hpp"
#include "optimization/solver/lbfgs.hpp"

namespace motion_planner::optimization {

template<int Degree>
class Backend {
    using Request = Problem<Degree>;
    using Curve = typename Request::Curve;
    Objective<Degree> objective_;
    Coordinates coordinates_;
    Variables variables_;
    typename Curve::Gradient gradient_;
    Index pieces_;
    Index extra_;

public:
    /** @brief 创建可重复离线求解的单线程实例。
     * @param problem 已冻结的世界系请求，内部保留副本。
     * @param minimum_s 正段时长下界（秒）。
     * @param scale_m 空间预条件尺度（米）。
     */
    Backend(const Request &problem, double minimum_s, double scale_m)
        : objective_(problem), coordinates_(problem.guide, minimum_s, scale_m),
          pieces_(problem.guide.durations_s.size()), extra_(problem.guide.boundary.size()) {}

    /** @brief 以物理量评价当前目标，供独立求解器及基准复用。
     * @param physical 时长和内点组成的物理向量。
     * @param[out] gradient 独立同序物理梯度，失败时不可读取。
     * @return 已加权目标，非法试探抛异常。
     */
    double evaluate(const Decision &physical, Decision &gradient) {
        unpack(physical, pieces_, variables_, extra_);
        const auto report = objective_.evaluate(variables_, gradient_);
        pack(gradient_.durations, gradient_.points, gradient, objective_.boundaryGradient());
        return report.total();
    }

    /** @brief 从同拓扑的任意物理种子执行一次联合优化。
     * @param seed 内点和时长，必须严格高于下界。
     * @param budget 本次独立预算。
     * @return 拥有无量纲决策的结果，须再解码并独立验证。
     */
    Solution solve(const Variables &seed, const Budget &budget) {
        const auto objective = [this](const Decision &physical, Decision &gradient) {
            return evaluate(physical, gradient);
        };
        return minimize(coordinates_, coordinates_.encode(seed), budget, objective);
    }

    /** @brief 从已接受的求解记录恢复物理候选，不使用可能被线搜索覆盖的缓存。
     * @param solution 当前请求的求解记录。
     * @return 独立物理副本，决策无效时为空。
     */
    std::optional<Variables> recover(const Solution &solution) const {
        Decision physical;
        Decision diagonal;
        if (!solution.isValid() || !coordinates_.decode(solution.decision, physical, diagonal)) {
            return std::nullopt;
        }
        Variables result;
        unpack(physical, pieces_, result, extra_);
        return result;
    }

    /** @brief 读取最近一次物理评价的轨迹，可能属于被拒绝的试探点。
     * @return 只读借用至下一次评价或析构，求解结果必须经 recover 恢复。
     */
    const Curve &lastTrial() const {
        return objective_.curve();
    }
};

}  // namespace motion_planner::optimization
