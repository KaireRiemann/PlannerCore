#pragma once

#include "model/planning_context.hpp"
#include "optimization/solver/preconditioner.hpp"

namespace motion_planner::simulation {

/** 仅用于静态森林仿真的静止到静止预览，禁止作为执行许可。 */
struct ForestOptions {
    optimization::MetricOptions metric;
    optimization::Policy policy;
    double segment_m = 0.75;
    int samples_per_piece = 20;
    int detour_steps = 4;
    std::size_t split_budget = 64;

    /** @brief 验证仿真走廊分段、显示粒度和求解配置。
     * @return 距离为正、预算合法且物理配置有效时为真。
     */
    bool isValid() const {
        constexpr int maximum_samples = 1024;
        constexpr int maximum_offsets = 64;
        return samples_per_piece <= maximum_samples && detour_steps <= maximum_offsets
            && metric.isValid() && policy.isValid() && std::isfinite(segment_m) && segment_m > 0.0
            && samples_per_piece > 0 && detour_steps >= 0 && split_budget > 0;
    }
};

/** @brief 创建只消费冻结 MapView 的七次样条仿真作业。
 * @param options 经校验的世界系米、秒配置，复制到无状态策略。
 * @return 可并发调用的独立预览策略。配置错误抛异常，缺证或求解失败不发布曲线。
 */
PreviewTask forestPreview(const ForestOptions &options);

}  // namespace motion_planner::simulation
