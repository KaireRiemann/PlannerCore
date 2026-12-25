#include "io/ros1/planner_io.hpp"

#include <motion_planner/PlannerStatus.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/MarkerArray.h>
#include <iomanip>
#include <sstream>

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

/** @brief 把同一世界系位置写入可视化轨迹，保留相对采样时间。
 * @param point 世界系位置，米。
 * @param elapsed_s 从预览起点算起的非负秒数。
 * @param[in,out] path 当前版本路径，路径头为预览参考时刻。
 */
void append(const Position &point, double elapsed_s, nav_msgs::Path &path) {
    geometry_msgs::PoseStamped pose;
    pose.header = path.header;
    pose.header.stamp += ros::Duration(elapsed_s);
    pose.pose.orientation.w = 1.0;
    pose.pose.position.x = point.x();
    pose.pose.position.y = point.y();
    pose.pose.position.z = point.z();
    path.poses.push_back(pose);
}

/** @brief 在仿真预览中展示相对时间进度和求解工作量，绝不反馈为机体位姿。
 * @param path 已复核的离散采样，世界系米及单调秒数。
 * @param header 当前报告坐标和 ROS 时刻。
 * @param[in,out] scene 本次显示图层，追加预览光点与统计标签。
 */
void showProgress(const PreviewPath &path, const std_msgs::Header &header,
                  visualization_msgs::MarkerArray &scene) {
    using Marker = visualization_msgs::Marker;
    constexpr double diameter_m = 0.15;
    constexpr double text_height_m = 0.17;
    constexpr double label_offset_m = 0.55;
    const double duration_s = path.elapsed_s.back();
    const double phase_s = std::fmod(header.stamp.toSec(), duration_s);
    const auto upper = std::upper_bound(path.elapsed_s.begin(), path.elapsed_s.end(), phase_s);
    const auto right = static_cast<std::size_t>(upper - path.elapsed_s.begin());
    const auto left = right - 1;
    const double interval_s = path.elapsed_s[right] - path.elapsed_s[left];
    const double ratio = (phase_s - path.elapsed_s[left]) / interval_s;
    const Position point = (1.0 - ratio) * path.samples_m[left] + ratio * path.samples_m[right];

    // 光点只说明当前候选的时间分配，每轮按 ROS 时间循环，不表示真实跟踪。
    Marker marker;
    marker.header = header;
    marker.ns = "time_sample";
    marker.type = Marker::SPHERE;
    marker.pose.orientation.w = 1.0;
    marker.pose.position.x = point.x();
    marker.pose.position.y = point.y();
    marker.pose.position.z = point.z();
    marker.scale.x = diameter_m;
    marker.scale.y = diameter_m;
    marker.scale.z = diameter_m;
    marker.color.r = 1.0;
    marker.color.g = 1.0;
    marker.color.b = 1.0;
    marker.color.a = 1.0;
    scene.markers.push_back(marker);

    // 标签与当前候选绑定，随地图作废一并清理。
    std::ostringstream label;
    label << "NUBS 7   |   " << path.boxes.size() << " segments   |   "
          << std::fixed << std::setprecision(2) << duration_s << " s   |   "
          << path.iterations << " iterations";
    const Position center = (path.guide_m.front() + path.guide_m.back()) / 2.0;
    marker.ns = "preview_summary";
    marker.type = Marker::TEXT_VIEW_FACING;
    marker.text = label.str();
    marker.scale.z = text_height_m;
    marker.pose.position.x = center.x();
    marker.pose.position.y = center.y();
    marker.pose.position.z = center.z() + label_offset_m;
    scene.markers.push_back(marker);
}

/** @brief 生成当前世代的目标球与已验证参考点走廊盒。
 * @param report 调度快照，路径失效时必须清除先前走廊。
 * @param header 当前世界坐标系与报告时间，仅读取。
 * @return 独占显示消息，首条清空此专用图层。
 */
visualization_msgs::MarkerArray scene(const Report &report, const std_msgs::Header &header) {
    using Marker = visualization_msgs::Marker;
    visualization_msgs::MarkerArray result;
    Marker marker;
    marker.header = header;
    marker.action = Marker::DELETEALL;
    result.markers.push_back(marker);
    if (!report.sample || !report.goal_m) {
        return result;
    }

    // 世界系球心表示真实三维目标，颜色与引导线和走廊区分。
    constexpr double diameter_m = 0.24;
    marker.action = Marker::ADD;
    marker.ns = "goal";
    marker.type = Marker::SPHERE;
    marker.pose.orientation.w = 1.0;
    marker.pose.position.x = report.goal_m->x();
    marker.pose.position.y = report.goal_m->y();
    marker.pose.position.z = report.goal_m->z();
    marker.scale.x = diameter_m;
    marker.scale.y = diameter_m;
    marker.scale.z = diameter_m;
    marker.color.r = 1.0;
    marker.color.b = 0.35;
    marker.color.a = 1.0;
    result.markers.push_back(marker);
    if (!report.trajectory) {
        return result;
    }

    showProgress(*report.trajectory, header, result);

    // 每段只画参考点可进入的盒，不重复扩张机体半径。
    marker.ns = "corridor";
    marker.type = Marker::CUBE;
    marker.color.r = 0.15;
    marker.color.g = 0.55;
    marker.color.b = 1.0;
    marker.color.a = 0.32;
    for (const auto &box : report.trajectory->boxes) {
        const Position center = (box.lower_m + box.upper_m) / 2.0;
        const Position span = box.upper_m - box.lower_m;
        ++marker.id;
        marker.pose.position.x = center.x();
        marker.pose.position.y = center.y();
        marker.pose.position.z = center.z();
        marker.scale.x = span.x();
        marker.scale.y = span.y();
        marker.scale.z = span.z();
        result.markers.push_back(marker);
    }
    return result;
}

} // namespace

PlannerIO::PlannerIO(ros::NodeHandle &node, Supervisor &supervisor, double period_s,
                     SimulationGoals goals)
    : supervisor_(supervisor), goals_(std::move(goals)) {
    // 只保留最新的目标和预览，不堆积已经被替换的指令。
    constexpr int latest_only = 1;
    status_ = node.advertise<PlannerStatus>("status", latest_only, true);
    preview_ = node.advertise<nav_msgs::Path>("preview", latest_only, true);
    guide_ = node.advertise<nav_msgs::Path>("guide", latest_only, true);
    corridors_ = node.advertise<visualization_msgs::MarkerArray>("scene", latest_only, true);
    if (goals_.click_height_m) {
        // 只有独立点击通道采用给定飞行高度，三维目标的 z 原样保留。
        click_ = node.subscribe<geometry_msgs::PoseStamped>("click", latest_only,
            [this](const geometry_msgs::PoseStamped::ConstPtr &message) {
                const auto &point = message->pose.position;
                supervisor_.setGoal({point.x, point.y, *goals_.click_height_m}, message->header.frame_id);
            });
    }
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
    const auto report = supervisor_.tick(now.toNSec(), Clock::now());
    if (goals_.initial_m && report.sample && report.phase == Phase::Idle) {
        // 只在第一份有效快照后设置一次，不能覆盖手动目标或在撤销后重新激活。
        if (report.generation == 0) {
            supervisor_.setGoal(*goals_.initial_m, report.sample->frame_id);
        }
        goals_.initial_m.reset();
    }
    publish(report, now);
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
    if (path.header.frame_id.empty() && goals_.click_height_m) {
        // 仿真首帧前只给空显示消息指定世界系，状态本身仍没有地图身份。
        path.header.frame_id = "world";
    }
    nav_msgs::Path guide;
    guide.header = path.header;
    if (report.phase == Phase::Preview && report.trajectory) {
        const auto &trajectory = *report.trajectory;
        status.has_trajectory = true;
        status.pieces = trajectory.boxes.size();
        status.duration_s = trajectory.elapsed_s.back();
        status.iterations = trajectory.iterations;
        status.evaluations = trajectory.evaluations;
        status.factorizations = trajectory.factorizations;
        for (std::size_t index = 0; index < trajectory.samples_m.size(); ++index) {
            append(trajectory.samples_m[index], trajectory.elapsed_s[index], path);
        }
        for (const auto &point : trajectory.guide_m) {
            append(point, 0.0, guide);
        }
    } else if (report.phase == Phase::Preview && report.isValid()) {
        append(report.sample->position_m, 0.0, path);
        append(*report.goal_m, 0.0, path);
    }
    guide_.publish(guide);
    corridors_.publish(scene(report, path.header));
    preview_.publish(path);
    status_.publish(status);
}

} // namespace motion_planner
