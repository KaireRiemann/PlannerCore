#pragma once

#include "runtime/navigation.hpp"
#include <motion_planner/NavigationStatus.h>
#include <visualization_msgs/MarkerArray.h>

namespace motion_planner::navigation {

/** @brief 生成导航标记，历史仅来自实际反馈，未来线取自精确执行多项式。
 * @param status 当前任务、执行曲线与已排期的后继。
 * @param message 当前时刻的同帧运行诊断。
 * @param trail 已测量的世界系位置序列，单位米。
 * @return 供 RViz 独立订阅的世界系标记集合。
 */
visualization_msgs::MarkerArray drawFlight(const Status &status, const NavigationStatus &message,
                                           const Path &trail);

/** @brief 绘制最近一次规划快照，首项清空独立 MarkerArray，绝不向执行器发布。
 * @param status 只读候选，绿色执行线由独立场景负责。
 * @param message 同一显示周期的 ROS 时间及世界系。
 * @param corridors 仅绘制候选 CIRI 棱边，未订阅时不支付求交开销。
 * @return 自有点列及文字，候选为空时只清屏。
 */
visualization_msgs::MarkerArray drawChannels(const Status &status, const NavigationStatus &message,
                                             bool corridors);

}  // namespace motion_planner::navigation
