#pragma once

#include "runtime/supervisor.hpp"
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>
#include <std_srvs/SetBool.h>
#include <std_srvs/Trigger.h>

namespace motion_planner {

/** 独立回调队列中的任务与诊断接口。禁止在此发布控制命令。 */
class PlannerIO {
public:
    /** @brief 注册单线程任务入口和墙钟心跳。
     * @param node 规划命名空间句柄，所属队列须覆盖本对象生命周期。
     * @param[in,out] supervisor 由组合入口持有，必须晚于本组件析构。
     * @param period_s 状态机调度周期（s），已校验为正。
     * @param goals 仿真专属目标设置，普通模式为空。
     */
    PlannerIO(ros::NodeHandle &node, Supervisor &supervisor, double period_s, SimulationGoals goals);

private:
    /** @brief 检查目标的世界系和位置，保留三维高度，不从朝向推断任务。
     * @param message 非空共享目标消息，位置单位 m，仅在回调中借用。
     */
    void goal(const geometry_msgs::PoseStamped::ConstPtr &message);

    /** @brief 从独立任务队列驱动预览检查与失联监测。
     * @param event 墙钟触发事件，报告另取 ROS 时钟。
     */
    void tick(const ros::WallTimerEvent &event);

    /** @brief 发布同一任务世代的状态和可视化路径，失效时清空旧路径。
     * @param report 本次调度的只读报告。
     * @param now 当前 ROS 时刻，区别于扫描时刻。
     */
    void publish(const Report &report, ros::Time now);

    /** @brief 取消当前预览任务。
     * @param request 空请求，仅借用。
     * @param[out] response 返回取消确认。
     * @return ROS 服务正常处理时为真。
     */
    bool cancel(std_srvs::Trigger::Request &request, std_srvs::Trigger::Response &response);

    /** @brief 暂停或恢复任务，暂停期间仍检查输入时效。
     * @param request data 为真表示暂停，为假表示恢复。
     * @param[out] response 状态切换确认。
     * @return ROS 服务正常处理时为真。
     */
    bool pause(std_srvs::SetBool::Request &request, std_srvs::SetBool::Response &response);

    Supervisor &supervisor_;
    ros::Publisher status_;
    ros::Publisher preview_;
    ros::Publisher guide_;
    ros::Publisher corridors_;
    ros::Subscriber click_;
    SimulationGoals goals_;
    ros::Subscriber goal_;
    ros::ServiceServer cancel_;
    ros::ServiceServer pause_;
    ros::WallTimer timer_;
};

} // namespace motion_planner
