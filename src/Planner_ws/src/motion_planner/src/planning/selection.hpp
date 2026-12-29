#pragma once

#include "planning/flight.hpp"

namespace motion_planner::navigation {

/** 所有指标都从同一接续时刻起算，排除引导吸引、软罚项及各自变量缩放。 */
struct Quality {
    double length_m = 0;
    double snap_energy = 0;
    double cost_s = 0;
    bool extra_clearance = false;

    /** @brief 检查弧长、积分 snap 平方和等效时间。
     * @return 全部有限且非负时为真。
     */
    bool isValid() const {
        return length_m >= 0 && snap_energy >= 0 && cost_s >= 0 &&
               std::isfinite(length_m + snap_energy + cost_s);
    }
};

/** @brief 从剩余七次曲线计算统一的物理代价及扩大包络的近端余量。
 * @param flight 已通过硬约束的主轨迹。
 * @param job 接续 ROS 时间、目标和只读地图。
 * @param settings 米秒制代价权重及触发切换的相对收益。
 * @return 仅用于择优，数值无效时不得据此替换原计划。
 */
Quality quality(const Flight &flight, const Request &job, const Settings &settings);

/** @brief 将实际余轨按各段均匀采样，供几何关联和显示，不能替代连续认证。
 * @param flight 有效七次轨迹。
 * @param switch_s 世界系 ROS 切换时刻（秒）。
 * @return 世界系米制点列，已执行完时仅有末点。
 */
Path remainingPath(const Flight &flight, double switch_s);

/** 仅供本轮比较的旧轨完整余段，时钟与所有新候选相同。 */
struct Incumbent {
    Path path_m;
    Quality value;
    bool verified = false;

    /** @brief 原轨被阻断时仍可用几何判断绕障方向，不参与迟滞择优。
     * @return 有效余轨具有完整时域且已在当前快照获证时为真。
     */
    bool isValid() const {
        return verified && path_m.size() >= 2 && value.isValid();
    }
};

/** @brief 对已执行曲线的精确右段做地图复核，不重新分配时间或继承旧证书。
 * @param job 同目标的父轨和未来 ROS 接续时间。
 * @param settings 包络、控制周期与证据策略。
 * @return 可供比较的余轨，风险、过短或无父轨时不允许保留。
 */
Incumbent inspectActive(const Request &job, const Settings &settings);

/** @brief 按相同物理时间的近端状态变化和空间阻断评价接续代价。
 * @param flight 通过硬认证的候选。
 * @param job 同时刻首端 PVAJ 和只读地图。
 * @param settings 巡航尺度与跨通道最小收益。
 * @param active 本轮切片与复核结果。
 * @param[in,out] view 已采样实际曲线，写入通道切换标记。
 * @return 连续性与切换迟滞的等效秒数，风险时为零。
 */
double switchCost(const Flight &flight, const Request &job, const Settings &settings,
                  const Incumbent &active, ChannelView &view);

}  // namespace motion_planner::navigation
