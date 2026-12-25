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

}  // namespace motion_planner::navigation
