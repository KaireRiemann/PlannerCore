#include "io/ros1/navigation_io.hpp"
#include "io/ros1/flight_scene.hpp"
#include <motion_planner/NavigationStatus.h>
#include <motion_planner/PlanningCycle.h>
#include <nav_msgs/Odometry.h>
#include <iomanip>
#include <sstream>
#include <visualization_msgs/MarkerArray.h>

namespace motion_planner::navigation {
namespace {

/** @brief 返回诊断用状态名。
 * @param phase 当前导航状态。
 * @return 进程生命周期内有效的常量字符串。
 */
const char *name(Phase phase) {
    switch (phase) {
        case Phase::WaitInput: return "WAIT_INPUT";
        case Phase::WaitGoal: return "WAIT_GOAL";
        case Phase::Planning: return "PLANNING";
        case Phase::Executing: return "EXECUTING";
        case Phase::Stopping: return "STOPPING";
        case Phase::Paused: return "PAUSED";
        case Phase::Recovery: return "RECOVERY";
        case Phase::GoalBlocked: return "GOAL_BLOCKED";
        case Phase::Settling: return "SETTLING";
        case Phase::Arrived: return "ARRIVED";
        case Phase::Fault: return "FAULT";
    }
    return "FAULT";
}

/** @brief 给出最近一次异步求解结果。
 * @param result 求解退出阶段。
 * @return 进程生命周期内有效的常量字符串。
 */
const char *outcome(Outcome result) {
    switch (result) {
        case Outcome::Ready: return "READY";
        case Outcome::KeptActive: return "KEPT_ACTIVE";
        case Outcome::SearchFailed: return "NO_ROUTE";
        case Outcome::SeedFailed: return "NO_TIMING";
        case Outcome::Infeasible: return "INFEASIBLE";
        case Outcome::Unverified: return "UNVERIFIED";
        case Outcome::Late: return "LATE";
        case Outcome::Error: return "ERROR";
    }
    return "ERROR";
}

/** @brief 诊断起点或目标的机体净空，不影响规划许可。
 * @param map 本周期冻结地图。
 * @param point_m 世界系机体中心（米）。
 * @param query 当前证据时效和真实机体包络。
 * @return 静态诊断文本，区分越窗、命中、证据过期和当前缺证。
 */
const char *areaStatus(const MapView &map, const Position &point_m, Query query) {
    if (!map.locate(point_m)) {
        return "OUTSIDE_WINDOW";
    }
    const auto verdict = map.checkSegment(point_m, point_m, query);
    if (verdict == Verdict::Clear) {
        return "CLEAR";
    }
    if (verdict == Verdict::Blocked) {
        return "BLOCKED";
    }

    // 仅为区分过期和从未证实的格子，忽略时效的查询结果绝不进入求解或执行。
    query.evidence_age_ns = query.until_ns;
    return map.checkSegment(point_m, point_m, query) == Verdict::Clear ? "EXPIRED" : "UNVERIFIED";
}

/** @brief 复制世界系三维坐标。
 * @param value 世界系位置（米）。
 * @return 独立的 ROS 点消息。
 */
geometry_msgs::Point point(const Position &value) {
    geometry_msgs::Point message;
    message.x = value.x();
    message.y = value.y();
    message.z = value.z();
    return message;
}
}  // namespace

Interface::Interface(ros::NodeHandle &node, Settings settings)
    : settings_(std::move(settings)), controller_(settings_) {
    click_ = node.subscribe<geometry_msgs::PoseStamped>("click", 1,
        [this](const geometry_msgs::PoseStamped::ConstPtr &message) { acceptGoal(*message, true); });
    goal_ = node.subscribe<geometry_msgs::PoseStamped>("goal", 1,
        [this](const geometry_msgs::PoseStamped::ConstPtr &message) { acceptGoal(*message, false); });
    reset_ = node.advertiseService("reset_fault", &Interface::reset, this);
    cancel_ = node.advertiseService("cancel", &Interface::cancel, this);
    pause_ = node.advertiseService("pause", &Interface::pause, this);
    command_ = node.advertise<nav_msgs::Odometry>("sim_reference", 1);
    status_ = node.advertise<NavigationStatus>("navigation", 1);
    channels_ = node.advertise<visualization_msgs::MarkerArray>("channels", 1);
    corridors_ = node.advertise<visualization_msgs::MarkerArray>("channel_corridors", 1);
    scene_ = node.advertise<visualization_msgs::MarkerArray>("scene", 1);
    constexpr int history = 100;
    cycles_ = node.advertise<PlanningCycle>("cycles", history);
    feedback_ = node.subscribe<nav_msgs::Odometry>("/Odometry", 1,
        [this](const nav_msgs::Odometry::ConstPtr &measurement) {
            if (measurement->header.frame_id == "world") {
                const auto &point_m = measurement->pose.pose.position;
                controller_.observe(measurement->header.stamp.toSec(), {point_m.x, point_m.y, point_m.z});
            }
        });
    ros::NodeHandle execution(node);
    execution.setCallbackQueue(&commands_);
    sampler_ = execution.createWallTimer(ros::WallDuration(control_period_s), &Interface::publishReference, this);
    timer_ = node.createWallTimer(ros::WallDuration(control_period_s), &Interface::tick, this);
}

void Interface::update(mapping::planning::MapSample sample) {
    if (!sample.isValid() || sample.frame_id != "world" || !sample.velocity_m_s) {
        throw std::runtime_error("navigation requires synchronized world pose and measured velocity");
    }
    Sample next = std::make_shared<const mapping::planning::MapSample>(std::move(sample));
    std::lock_guard<std::mutex> guard(mutex_);
    if (latest_ && (next->map_id != latest_->map_id || next->view->revision() <= latest_->view->revision() ||
                    next->view->stampNs() <= latest_->view->stampNs())) {
        throw std::runtime_error("navigation map stream changed");
    }
    latest_.swap(next);
    received_ = Clock::now();
}

void Interface::acceptGoal(const geometry_msgs::PoseStamped &message, bool planar) {
    if (message.header.frame_id != "world") {
        ROS_WARN("Navigation requires a goal in world");
        return;
    }
    const auto &target = message.pose.position;
    const Position goal(target.x, target.y, planar ? settings_.click_height_m : target.z);
    const auto generation = controller_.status().generation;
    controller_.setGoal(goal);
    const auto &status = controller_.status();
    if (status.phase == Phase::Fault) {
        ROS_ERROR("[FSM] FAULT locked. Once stopped and clear, call /planner/reset_fault, then resend goal.");
    } else if (generation == status.generation) {
        ROS_WARN("[FSM] Ignored duplicate active goal or invalid coordinates");
    } else {
        trail_.clear();
        ROS_INFO_STREAM("[FSM] goal #" << status.generation << " world=(" << goal.transpose() << ") m");
    }
}

bool Interface::reset(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &response) {
    Sample sample;
    {
        std::lock_guard<std::mutex> guard(mutex_);
        sample = latest_;
    }
    response.success = controller_.resetFault(sample, ros::Time::now().toSec());
    response.message = response.success ? "WAIT_GOAL: send a new goal" :
        "Requires FAULT, fresh post-fault map, stationary odometry and clear body footprint";
    return true;
}

bool Interface::cancel(std_srvs::Trigger::Request &, std_srvs::Trigger::Response &response) {
    controller_.cancel();
    response.success = true;
    return true;
}

bool Interface::pause(std_srvs::SetBool::Request &request, std_srvs::SetBool::Response &response) {
    controller_.pause(request.data);
    response.success = true;
    return true;
}

void Interface::tick(const ros::WallTimerEvent &) {
    Sample sample;
    {
        std::lock_guard<std::mutex> guard(mutex_);
        if (latest_ && std::chrono::duration<double>(Clock::now() - received_).count() <= settings_.timeout_s) {
            sample = latest_;
        }
    }

    // 理想模型仅做平移，机体朝向 +X，子系线速度与世界系一致。
    const auto stamp = ros::Time::now();
    const auto start = Clock::now();
    const auto state = controller_.tick(sample, stamp.toSec());
    const double controller_ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
    const auto &status = controller_.status();
    const double fresh_s = sample ? sample->view->stampNs() / ns_per_s + settings_.timeout_s : 0.0;
    {
        // 候选必须经过监督线程提交。已锁停车分支到时独立执行，未获证的旧尾禁止发布。
        std::lock_guard<std::mutex> guard(execution_mutex_);
        active_ = status.executing;
        brake_ = status.scheduled ? Plan{} : status.backup;
        authorized_s_ = stamp.toSec();
        valid_until_s_ = status.hazard && !brake_ ? std::min(fresh_s, status.hazard->clear_until_s) : fresh_s;
        lease_ = start + std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(std::min(settings_.timeout_s, settings_.lead_s)));
        if (active_ || !sample || status.phase == Phase::Fault || status.phase == Phase::WaitInput) {
            terminal_.reset();
        } else if (state) {
            terminal_ = state;
        }
    }
    report(sample, stamp.toSec());
    publishCycle(stamp, sample, controller_ms);
    constexpr double display_hz = 10.0;
    if (stamp.toSec() >= next_display_s_) {
        display(stamp, sample);
        next_display_s_ = stamp.toSec() + 1.0 / display_hz;
    }
}

void Interface::publishReference(const ros::WallTimerEvent &) {
    std::optional<State> state;
    ros::Time stamp;
    {
        std::lock_guard<std::mutex> guard(execution_mutex_);
        stamp = ros::Time::now();
        const double now_s = stamp.toSec();
        if (now_s < authorized_s_ || now_s > valid_until_s_ || Clock::now() >= lease_) {
            return;
        }
        const Plan &plan = brake_ && now_s >= brake_->start_s ? brake_ : active_;
        if (plan) {
            state = plan->evaluate(now_s);
        } else {
            state = terminal_;
        }
    }

    // 只投递平移仿真命令，发布发生在执行快照锁之外。
    if (state) {
        nav_msgs::Odometry command;
        command.header.stamp = stamp;
        command.header.frame_id = "world";
        command.child_frame_id = "forest_body";
        command.pose.pose.position = point(state->col(Location));
        command.pose.pose.orientation.w = 1.0;
        command.twist.twist.linear.x = state->col(Speed).x();
        command.twist.twist.linear.y = state->col(Speed).y();
        command.twist.twist.linear.z = state->col(Speed).z();
        command_.publish(command);
    }
}

void Interface::report(const Sample &sample, double now_s) {
    const auto &status = controller_.status();
    const bool hazard = status.hazard.has_value();
    const bool urgent = logged_hazard_ != hazard || logged_brakes_ != status.brakes ||
                        logged_revoked_ != status.revoked;
    const bool changed = !logged_phase_ || *logged_phase_ != status.phase;
    const bool idle = status.phase == Phase::WaitGoal || status.phase == Phase::Arrived ||
                      status.phase == Phase::Paused || status.phase == Phase::Fault ||
                      status.phase == Phase::GoalBlocked;
    if (!urgent && !changed && (idle || now_s < next_report_s_)) {
        return;
    }

    // 记录有业务意义的状态变化。静止重试时不让 PLANNING/RECOVERY 交替刷屏。
    const bool retry = logged_phase_ && (*logged_phase_ == Phase::Planning || *logged_phase_ == Phase::Recovery) &&
                       (status.phase == Phase::Planning || status.phase == Phase::Recovery);
    if (retry && !urgent && now_s < next_report_s_) {
        return;
    }
    constexpr double report_period_s = 1.0;
    next_report_s_ = now_s + report_period_s;
    std::ostringstream line;
    line << std::fixed << std::setprecision(2) << "[FSM] " << name(status.phase)
         << " goal=" << status.generation;
    if (sample && sample->velocity_m_s && status.goal_m) {
        line << " distance=" << (*status.goal_m - sample->position_m).norm()
             << "m speed=" << sample->velocity_m_s->norm() << "m/s";
    }
    // 直接查询当帧目标包络，便于区分已知命中、观测不足和求解失败。
    const bool seeking = status.phase == Phase::Planning || status.phase == Phase::Recovery;
    if (status.phase == Phase::GoalBlocked) {
        line << " goal_area=BLOCKED waiting for clearance or another goal";
    }
    if (seeking && status.goal_m && sample && sample->view) {
        const Query query{static_cast<std::uint64_t>(std::ceil((now_s + settings_.lead_s) * ns_per_s)),
                          static_cast<std::uint64_t>(settings_.evidence_s * ns_per_s), settings_.half_extent_m};
        line << " start_area=" << areaStatus(*sample->view, sample->position_m, query)
             << " goal_area=" << areaStatus(*sample->view, *status.goal_m, query);
    }
    if (status.goal_m && status.plan_ms > 0) {
        line << " last_solve=" << outcome(status.last) << " " << status.plan_ms << "ms"
             << " channel=" << (status.executing ? status.executing->channel_id : 0)
             << " candidates=" << status.channels.size() << " switches=" << status.channel_switches
             << " joins=" << status.replacements << "/" << status.replans
             << " brakes=" << status.brakes << " revoked=" << status.revoked;
    }
    if (hazard) {
        line << (status.hazard->verdict == Verdict::Blocked ? " blocked" : " unverified");
        line << " clear_prefix=" << status.hazard->clear_until_s - now_s << "s";
    }
    if (status.backup) {
        line << " brake_in=" << status.backup->start_s - now_s << "s";
    }

    // 故障保持锁定，明确提示恢复前提。普通拒绝允许在旧轨上继续规划。
    if (status.phase == Phase::Fault) {
        switch (status.fault) {
            case FaultCause::Clock:
                line << " clock regression";
                break;
            case FaultCause::NoSafeStop:
                line << " no verified continuation or braking branch";
                break;
            case FaultCause::Worker:
                line << " planning exception";
                break;
            case FaultCause::None: break;
        }
        ROS_ERROR_STREAM(line.str() << " | once stopped and clear: rosservice call /planner/reset_fault");
    } else if (status.phase == Phase::GoalBlocked || hazard || logged_revoked_ != status.revoked || status.phase == Phase::Recovery) {
        ROS_WARN_STREAM(line.str());
    } else {
        ROS_INFO_STREAM(line.str());
    }
    logged_phase_ = status.phase;
    logged_hazard_ = hazard;
    logged_revoked_ = status.revoked;
    logged_brakes_ = status.brakes;
}

void Interface::publishCycle(ros::Time stamp, const Sample &sample, double controller_ms) {
    const auto &status = controller_.status();
    const auto &cycle = status.cycle;
    if ((!cycle.reviewed && !cycle.completed && !cycle.rolling_ms) || cycles_.getNumSubscribers() == 0) {
        return;
    }
    PlanningCycle message;
    message.header.stamp = stamp;
    message.header.frame_id = "world";
    message.reviewed = cycle.reviewed;
    message.reused_proofs = cycle.reused_proofs;
    if (sample) {
        message.revision = sample->view->revision();
        message.mapping_ms = sample->mapping_ms;
        message.snapshot_ms = sample->snapshot_ms;
        message.map_age_ms = (stamp.toSec() - sample->view->stampNs() / ns_per_s) * 1e3;
    }
    message.safety_ms = cycle.safety_ms;
    message.reserve_ms = cycle.reserve_ms;
    message.skipped = cycle.skipped;
    message.rolling_worker_ms = cycle.rolling_worker_ms;
    message.rolling_latency_ms = cycle.rolling_ms;
    message.refreshed = cycle.refreshed;
    message.preempted = cycle.preempted;
    message.controller_ms = controller_ms;

    // 求解器数据按后台作业回收时刻记录，不能把上一帧的结果重复计入。
    if (cycle.completed) {
        const auto &stages = *cycle.completed;
        message.completed = true;
        message.replan = cycle.replan;
        message.urgent = cycle.urgent;
        message.outcome = outcome(status.last);
        message.reuse_ms = stages.reuse_ms;
        message.search_ms = stages.search_ms;
        message.corridor_ms = stages.corridor_ms;
        message.guide_ms = stages.guide_ms;
        message.solve_ms = stages.solve_ms;
        message.verify_ms = stages.verify_ms;
        message.comparisons = stages.comparisons;
        message.reroutes = stages.reroutes;
        message.pruned = stages.pruned;
        message.backup_ms = stages.backup_ms;
        message.backup_pieces = stages.backup_pieces;
        message.exit_speed_m_s = stages.exit_speed_m_s;
        message.optimized_stop = stages.optimized_stop;
        message.guide_length_m = stages.guide_length_m;
        message.reused_m = stages.reused_m;
        message.worker_ms = status.plan_ms;
        message.iterations = stages.iterations;
        message.evaluations = stages.evaluations;
        message.solves = stages.solves;
        message.candidates = stages.candidates;
        message.feasible = stages.feasible;
        message.warm_solves = stages.warm_solves;
        message.shared_regions = stages.shared_regions;
        message.historical_regions = stages.historical_regions;
        message.reconnected = stages.reconnected;
        message.selection_ms = stages.selection_ms;
        message.carry_verified = stages.carry_verified;
        message.kept_after_failure = stages.kept_after_failure;

        // 零步是有效初值，使用空序列单独表示没有可行步。
        for (const auto &trial : stages.trials) {
            auto &row = message.trials.emplace_back();
            row.source = trial.source;
            row.stop = trial.stop;
            row.steps = trial.steps;
            row.pieces = trial.pieces;
            row.evaluations = trial.evaluations;
            row.solve_ms = trial.solve_ms;
            row.certified = trial.certified;
            row.selected = trial.selected;
            if (trial.first_clear) {
                row.first_clear.push_back(*trial.first_clear);
            }
            if (trial.best_step) {
                row.best_step.push_back(*trial.best_step);
            }
        }
    }
    cycles_.publish(message);
}

void Interface::display(ros::Time stamp, const Sample &sample) {
    const auto &status = controller_.status();
    NavigationStatus message;
    message.header.frame_id = "world";
    message.header.stamp = stamp;
    message.phase = name(status.phase);
    message.outcome = outcome(status.last);
    message.generation = status.generation;
    message.sequence = status.sequence;
    message.map_revision = sample ? sample->view->revision() : 0;
    message.has_goal = status.goal_m.has_value();
    if (status.goal_m) {
        message.goal = point(*status.goal_m);
    }
    message.planning = status.planning;
    message.joins = status.joins;
    message.channel_switches = status.channel_switches;
    message.candidate_count = static_cast<int>(status.channels.size());
    message.searches = status.searches;
    message.brakes = status.brakes;
    message.revoked = status.revoked;
    message.rejected = status.rejected;
    message.max_join_error = status.join_error;
    message.planning_ms = status.plan_ms;

    // 区分真正切入的制动、仅预留的分支以及通过正常接续解除的预警。
    message.replans = status.replans;
    message.replacements = status.replacements;
    message.urgent_attempts = status.urgent_attempts;
    message.forecasts = status.forecasts;
    message.reserves = status.reserves;
    message.recoveries = status.recoveries;
    message.emergencies = status.emergencies;
    message.reused_plans = status.reused_plans;
    message.reused_edges = status.reused_edges;
    message.reused_boxes = status.reused_boxes;
    message.max_position_error_m = status.max_error.col(Location).maxCoeff();
    message.max_velocity_error_m_s = status.max_error.col(Speed).maxCoeff();
    message.max_acceleration_error_m_s2 = status.max_error.col(Acceleration).maxCoeff();
    message.max_jerk_error_m_s3 = status.max_error.col(Jerk).maxCoeff();
    if (status.hazard) {
        message.has_hazard = true;
        message.prefix_s = status.hazard->clear_until_s - stamp.toSec();
    }
    if (status.backup) {
        message.has_backup = true;
        message.brake_in_s = status.backup->start_s - stamp.toSec();
    }
    if (const auto &active = status.executing) {
        message.iterations = active->iterations;
        message.channel_id = active->channel_id;
        message.expanded = active->route.expanded;
        message.final_leg = active->route.final;
        message.remaining_s = active->start_s + active->ends_s.back() - stamp.toSec();
    }
    status_.publish(message);

    // 限制长时间仿真的显示内存，轨迹线只使用独立传感器反馈。
    constexpr double spacing_m = 0.03;
    constexpr std::size_t history_size = 4096;
    if (sample && (trail_.empty() || (sample->position_m - trail_.back()).norm() >= spacing_m)) {
        trail_.push_back(sample->position_m);
        if (trail_.size() > history_size) {
            trail_.erase(trail_.begin());
        }
    }
    if (scene_.getNumSubscribers() > 0) {
        scene_.publish(drawFlight(status, message, trail_));
    }

    // 独立图层各自发送 DELETEALL，未订阅候选凸域时不枚举半空间交线。
    if (channels_.getNumSubscribers() > 0) {
        channels_.publish(drawChannels(status, message, false));
    }
    if (corridors_.getNumSubscribers() > 0) {
        corridors_.publish(drawChannels(status, message, true));
    }
}

}  // namespace motion_planner::navigation
