#pragma once

#include "model/planning_context.hpp"
#include <ros/node_handle.h>

namespace motion_planner {

/** @brief 解析规划命名空间下的距离与时钟预算，缺项或超界抛出异常。
 * @param node 已绑定到规划命名空间的 ROS 句柄，初始化阶段借用。
 * @return 包络采用米，时效转换为整数纳秒的纯内存配置。
 */
Options readOptions(const ros::NodeHandle &node);

/** @brief 读取状态机轮询周期，单调时钟看门狗独立于仿真时钟。
 * @param node 规划命名空间句柄。
 * @param options 已校验的输入超时配置。
 * @return 小于地图超时的正周期（s），无效时抛异常。
 */
double readPeriod(const ros::NodeHandle &node, const Options &options);

} // namespace motion_planner
