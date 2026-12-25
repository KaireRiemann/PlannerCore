#pragma once

#include "model/planning_context.hpp"
#include <ros/node_handle.h>

namespace motion_planner {

/** @brief 解析规划命名空间下的距离与时钟预算，缺项或超界抛出异常。
 * @param node 已绑定到规划命名空间的 ROS 句柄，初始化阶段借用。
 * @return 包络采用米，时效转换为整数纳秒的纯内存配置。
 */
Options readOptions(const ros::NodeHandle &node);

/** @brief 读取森林专用的一次性世界系目标和 RViz 二维点击高度。
 * @param node 规划命名空间句柄，只在启动时借用。
 * @return 真实预览模式均为空，仿真参数非法时抛异常。
 */
SimulationGoals readSimulationGoals(const ros::NodeHandle &node);

/** @brief 按显式模式构造预览策略，仿真设置只在森林预览中解析。
 * @param node 初始化期间借用的规划命名空间句柄。
 * @return 普通模式返回空策略以选择原直线预览，仿真模式返回已校验的样条作业。
 */
PreviewTask readPreviewTask(const ros::NodeHandle &node);

/** @brief 读取状态机轮询周期，单调时钟看门狗独立于仿真时钟。
 * @param node 规划命名空间句柄。
 * @param options 已校验的输入超时配置。
 * @return 小于地图超时的正周期（s），无效时抛异常。
 */
double readPeriod(const ros::NodeHandle &node, const Options &options);

} // namespace motion_planner
