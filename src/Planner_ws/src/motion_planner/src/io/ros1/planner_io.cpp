#include "io/ros1/planner_io.hpp"

#include <motion_planner/PlannerStatus.h>
#include <nav_msgs/Path.h>

namespace motion_planner {
namespace {

/** @brief 为状态消息提供稳定的阶段名称。
 * @param phase 监督器阶段。
 * @return 当前阶段的 ASCII 名称，未知值保守报告故障。
 */
std::string phaseName(Phase phase) {
    switch (phase) {
        case Phase::WaitInput:
            return "WAIT_INPUT";
        case Phase::Idle:
            return "IDLE";
        case Phase::Checking:
            return "CHECKING";
        case Phase::Preview:
            return "PREVIEW";
        case Phase::Blocked:
            return "BLOCKED";
        case Phase::Unverified:
            return "UNVERIFIED";
        case Phase::Paused:
            return "PAUSED";
        case Phase::Fault:
            return "FAULT";
    }
    return "FAULT";
}

} // namespace

PlannerIO::PlannerIO(ros::NodeHandle &node, Supervisor &supervisor, double period_s)
    : supervisor_(supervisor) {
    // 只保留最新的目标和预览，不堆积已经被替换的指令。
    constexpr int latest_only = 1;
    status_ = node.advertise<PlannerStatus>("status", latest_only, true);
    preview_ = node.advertise<nav_msgs::Path>("preview", latest_only, true);
    goal_ = node.subscribe("goal", latest_only, &PlannerIO::goal, this);
    cancel_ = node.advertiseService("cancel", &PlannerIO::cancel, this);
    pause_ = node.advertiseService("pause", &PlannerIO::pause, this);
    timer_ = node.createWallTimer(ros::WallDuration(period_s), &PlannerIO::tick, this);
}

void PlannerIO::goal(const geometry_msgs::PoseStamped::ConstPtr &message) {
    const auto &point = message->pose.position;
    if (!supervisor_.setGoal({point.x, point.y, point.z}, message->header.frame_id)) {
        ROS_WARN("Goal rejected: check map availability, world frame and position");
    }
}

bool PlannerIO::cancel(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &response) {
    supervisor_.cancel();
    response.success = true;
    response.message = "cancelled";
    return true;
}

bool PlannerIO::pause(std_srvs::SetBool::Request &request, std_srvs::SetBool::Response &response) {
    supervisor_.setPaused(request.data);
    response.success = true;
    response.message = request.data ? "paused" : "resumed";
    return true;
}

void PlannerIO::tick(const ros::WallTimerEvent &) {
    const auto now = ros::Time::now();
    publish(supervisor_.tick(now.toNSec(), Clock::now()), now);
}

void PlannerIO::publish(const Report &report, ros::Time now) {
    // 状态包含实际地图版本，等待首帧时地图身份留空。
    PlannerStatus status;
    status.header.stamp = now;
    status.phase = phaseName(report.phase);
    status.generation = report.generation;
    status.has_goal = report.goal_m.has_value();
    if (report.sample) {
        status.header.frame_id = report.sample->frame_id;
        status.map_id = report.sample->map_id;
        status.map_revision = report.sample->view->revision();
        status.map_stamp.fromNSec(report.sample->view->stampNs());
    }

    // 空路径清除上一个锁存预览，避免取消或地图过期后继续显示。
    nav_msgs::Path path;
    path.header = status.header;
    if (report.phase == Phase::Preview && report.isValid()) {
        for (const auto &point : {report.sample->position_m, *report.goal_m}) {
            geometry_msgs::PoseStamped pose;
            pose.header = path.header;
            pose.pose.orientation.w = 1;
            pose.pose.position.x = point.x();
            pose.pose.position.y = point.y();
            pose.pose.position.z = point.z();
            path.poses.push_back(pose);
        }
    }
    preview_.publish(path);
    status_.publish(status);
}

} // namespace motion_planner
