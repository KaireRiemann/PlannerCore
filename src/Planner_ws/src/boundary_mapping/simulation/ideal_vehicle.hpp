#pragma once

#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <cmath>

namespace forest_simulation {

/** 理想跟踪模型。姿态固定水平朝向世界 +X，子系速度与世界系速度一致。仅渲染线程访问。 */
class IdealVehicle {
    nav_msgs::Odometry state_;
    ros::Subscriber reference_;
    double timeout_s_;

    /** @brief 接收规划器的绝对位置参考，拒绝非有限、乱序及过期命令。
     * @param message ROS 共享的非空仿真参考，世界系米、米每秒，借用至回调结束。
     */
    void follow(const nav_msgs::Odometry::ConstPtr &message) {
        const auto &point = message->pose.pose.position;
        const auto &speed = message->twist.twist.linear;
        const double age_s = (ros::Time::now() - message->header.stamp).toSec();
        if (message->header.frame_id != state_.header.frame_id || age_s < 0 || age_s > timeout_s_ ||
            message->header.stamp <= state_.header.stamp || !std::isfinite(point.x) ||
            !std::isfinite(point.y) || !std::isfinite(point.z) || !std::isfinite(speed.x) ||
            !std::isfinite(speed.y) || !std::isfinite(speed.z)) {
            return;
        }
        state_.header.stamp = message->header.stamp;
        state_.pose.pose.position = point;
        state_.twist.twist.linear = speed;
    }

public:
    /** @brief 初始化静止悬停位置，仅在仿真跟踪模式下订阅参考。
     * @param node 仿真节点私有命名空间，仅构造时借用。
     * @param enabled 是否由轨迹参考驱动传感器位姿。
     */
    IdealVehicle(ros::NodeHandle &node, bool enabled)
        : timeout_s_(node.param("reference_timeout_s", 0.3)) {
        state_.header.frame_id = "world";
        state_.child_frame_id = "forest_body";
        state_.pose.pose.orientation.w = 1.0;
        state_.pose.pose.position.z = node.param("start_height_m", 2.0);
        if (!std::isfinite(state_.pose.pose.position.z) || !(timeout_s_ > 0 && std::isfinite(timeout_s_))) {
            throw std::invalid_argument("invalid simulation origin or timeout");
        }
        if (enabled) {
            reference_ = node.subscribe("reference", 1, &IdealVehicle::follow, this,
                                        ros::TransportHints().tcpNoDelay());
        }
    }

    /** @brief 在渲染时刻采样最近的指令，丢失指令则原地悬停。
     * @return 与本帧点云配对的世界位姿和机体系速度，不向前外推。
     */
    nav_msgs::Odometry observe() const {
        auto sample = state_;
        sample.header.stamp = ros::Time::now();
        if ((sample.header.stamp - state_.header.stamp).toSec() > timeout_s_) {
            sample.twist.twist = {};
        }
        return sample;
    }
};

}  // namespace forest_simulation
