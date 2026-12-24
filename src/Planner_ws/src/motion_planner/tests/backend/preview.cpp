#include "verification/offline_preview.hpp"
#include "line_scene.hpp"
#include <iostream>

namespace motion_planner::verification {

/** @brief 检查实际地图适配层的三态判定、制动复用和任务隔离。
 * @param hit 是否在停车轨迹中点插入实测障碍。
 * @return 结果符合预期且旧许可在快照和世代改变后失效时为真。
 */
template<int Degree>
bool replay(bool hit) {
    constexpr std::uint64_t stamp_ns = 1000000000;
    constexpr std::uint64_t timeout_ns = 100000000;
    constexpr std::uint64_t evidence_ns = 6000000000;
    constexpr double stop_duration_s = 4.0;
    PlanningContext job;
    job.sample = std::make_shared<MapSample>(mapping::fixtures::lineScene(stamp_ns, hit));
    job.generation = 1;
    job.goal_m = {4.5, 0.5, 0.5};
    job.options = Options{timeout_ns, evidence_ns, 0.1, 0.05};
    const Window window{stamp_ns + timeout_ns, stamp_ns + timeout_ns, 32, 8};

    // 单段静止到静止轨迹，走廊遵守世界系米制约定。
    optimization::Problem<Degree> problem;
    problem.head.col(optimization::Position) = job.sample->position_m;
    problem.tail.col(optimization::Position) = job.goal_m;
    problem.guide.durations_s = Eigen::VectorXd::Constant(1, stop_duration_s);
    problem.corridors.push_back({{Position::UnitX(), -5.0}, {-Position::UnitX(), 1.0}});
    optimization::Continuation<Degree> backup{problem.head, problem.tail, problem.guide};
    const auto check = [&](const PlanningContext &latest) {
        return review(job, latest, window, stamp_ns, problem, backup, Purpose::Stop);
    };
    if (check(job) != (hit ? Preview::Blocked : Preview::Clear)) {
        return false;
    }

    // 新任务和新扫描分别使旧作业无效，重新提交旧物理轨迹仍须完整重验。
    auto latest = job;
    ++latest.generation;
    if (check(latest) != Preview::Stale) {
        return false;
    }
    latest = job;
    latest.sample = std::make_shared<MapSample>(mapping::fixtures::lineScene(stamp_ns + 1, !hit));
    if (check(latest) != Preview::Stale || current(job, job, window, window.switch_ns + 1)) {
        return false;
    }
    const auto renewed = review(latest, latest, window, stamp_ns + 1, problem, backup, Purpose::Stop);
    if (renewed != (hit ? Preview::Clear : Preview::Blocked)) {
        return false;
    }
    latest = job;
    latest.options.evidence_age_ns = timeout_ns;
    if (check(latest) != Preview::Stale) {
        return false;
    }

    // 不能在起点速度不连续或终点仍以非零速度运动时复用停车备份。
    backup.head.col(optimization::Velocity).x() = 0.1;
    if (check(job) != Preview::Discontinuous) {
        return false;
    }
    backup.head = problem.head;
    problem.tail.col(optimization::Velocity).x() = 0.1;
    backup.tail = problem.tail;
    return check(job) == Preview::Discontinuous;
}

}  // namespace motion_planner::verification

/** @brief 在内存地图上分别回放五次和七次主备预览复核。
 * @return 所有版本与碰撞断言通过为零，失败返回非零。
 */
int main() {
    using motion_planner::verification::replay;
    for (bool hit : {false, true}) {
        if (!replay<5>(hit) || !replay<7>(hit)) {
            std::cerr << "offline preview check failed, hit=" << hit << std::endl;
            return 1;
        }
    }
    return 0;
}
