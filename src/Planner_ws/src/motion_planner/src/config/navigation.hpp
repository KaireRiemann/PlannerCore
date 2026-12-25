#pragma once

#include "planning/flight.hpp"
#include <ros/node_handle.h>

namespace motion_planner::navigation {
/** @brief 从独立的导航命名空间读取静态森林参数。
 * @param node 仅在解析期间借用，距离为米，时间为秒。
 * @return 已校验的配置，字段非法时在启动阶段抛异常。
 */
Settings readSettings(const ros::NodeHandle &node);
}  // namespace motion_planner::navigation
