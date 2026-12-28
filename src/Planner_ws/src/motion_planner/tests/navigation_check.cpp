#include "runtime/navigation.hpp"
#include "planning/continuation.hpp"
#include "line_scene.hpp"
#include <iostream>
#include <thread>

namespace {
using namespace motion_planner::navigation;
constexpr double start_s = 1000.0;
const Position target_m(4.5, 0.5, 0.5);

/** @brief 为四米窄通道夹具保留短程动态限制。
 * @return 与该测试固定障碍及预警时刻一致的独立参数。
 */
Settings narrowLimits() {
    Settings settings;
    settings.search.horizon_m = 5.0;
    settings.search.edge_m = 1.6;
    settings.reuse_m = 2.0;
    settings.cruise_m_s = 2.15;
    settings.max_speed_m_s = 2.6;
    settings.max_acceleration_m_s2 = 6.0;
    settings.max_jerk_m_s3 = 25.0;
    settings.snap_weight = 0.001;
    return settings;
}

/** @brief 无论是否启用 NDEBUG 均执行测试断言。
 * @param valid 被检条件。
 * @param message 非空静态诊断，借用至返回。
 */
void require(bool valid, const char *message) {
    if (!valid) {
        throw std::runtime_error(message);
    }
}

/** @brief 构造单行可通行证据，速度可显式缺失。
 * @param stamp_s 模拟绝对 ROS 秒。
 * @param hit 是否在单行通道中插入同帧命中。
 * @param measured 是否提供静止速度反馈。
 * @return 具有独立寿命的世界系快照。
 */
Sample scene(double stamp_s, bool hit = false, bool measured = true) {
    auto map = mapping::fixtures::lineScene(static_cast<std::uint64_t>(stamp_s * ns_per_s), hit);
    if (measured) {
        map.velocity_m_s = Position::Zero();
    }
    return std::make_shared<const mapping::planning::MapSample>(std::move(map));
}

/** @brief 在窄通道中验证轨迹接续、静止末端与新增障碍的扫掠复核。 */
void testTrajectory() {
    auto settings = narrowLimits();
    Request job;
    job.sample = scene(start_s);
    job.goal_m = target_m;
    job.head.col(Location) = job.sample->position_m;
    job.switch_s = start_s + settings.lead_s;
    job.generation = 1;
    job.deadline = Clock::now() + std::chrono::seconds(2);
    const auto initial = plan(job, settings);
    require(initial.isValid() && initial.flight && initial.flight->route.final, "first leg");

    // 按绝对时间截取非零速度，而非静止重启，检查四阶连接。
    const auto &flight = *initial.flight;
    const auto &standby = flight.prepared;
    require(standby && standby->braking && standby->parent == job.parent + 1 &&
            standby->review(*job.sample->view, settings, job.switch_s) == Verdict::Clear, "no standby");
    const double split_s = standby->start_s;
    require((standby->evaluate(split_s) - flight.evaluate(split_s)).norm() < 1e-7, "standby PVAJ");
    const double join_s = job.switch_s + flight.ends_s.back() / 3.0;
    job.head = flight.evaluate(join_s);
    job.switch_s = join_s;
    job.previous = initial.flight;
    job.parent = 1;
    const Query query{static_cast<std::uint64_t>(join_s * ns_per_s),
                      static_cast<std::uint64_t>(settings.evidence_s * ns_per_s), settings.half_extent_m};
    const auto reused = continuation(job, settings, query);
    require(reused.isValid() && reused.retained > 0 && !reused.durations_s.empty(), "no reusable guide");
    const double knot_s = flight.start_s + flight.ends_s.front();
    require(std::abs(reused.durations_s.front() - (knot_s - join_s)) < 1e-9 &&
            (reused.points_m.back() - flight.evaluate(knot_s).col(Location)).norm() < 1e-9, "timing lost");
    job.reuse_until_s = join_s;
    require(continuation(job, settings, query).regions.empty(), "reused unsafe guide");
    job.reuse_until_s.reset();
    const auto next = plan(job, settings);
    require(next.flight && job.head.col(Speed).norm() > settings.tolerance_m_s, "moving join");
    constexpr double tolerance = 1e-7;
    require((next.flight->evaluate(join_s) - job.head).cwiseAbs().maxCoeff() < tolerance, "PVAJ");
    const State terminal = flight.evaluate(flight.start_s + flight.ends_s.back());
    require((terminal.col(Location) - target_m).norm() < tolerance &&
            terminal.rightCols(State::ColsAtCompileTime - Speed).norm() < tolerance, "stop boundary");

    // 单次新命中即可阻止继续执行原曲线。
    const auto changed = scene(start_s, true);
    require(flight.review(*changed->view, settings, start_s) == Verdict::Blocked, "hit ignored");
    const auto prefix = flight.forecast(*changed->view, settings, flight.start_s);
    require(prefix.isValid() && prefix.verdict == Verdict::Blocked &&
            prefix.clear_until_s > flight.start_s + settings.lead_s &&
            prefix.interval_end_s - prefix.clear_until_s <= control_period_s, "forecast window");
    constexpr double obstacle_edge_m = 3.0;
    const double boundary_m = obstacle_edge_m - settings.half_extent_m;
    require(flight.evaluate(prefix.clear_until_s).col(Location).x() < boundary_m &&
            flight.evaluate(prefix.interval_end_s).col(Location).x() >= boundary_m, "missed first contact");
    const auto safe = brake(job, settings);
    require(safe && safe->braking && (safe->evaluate(join_s) - job.head).norm() < tolerance, "brake join");
}

/** @brief 按真实高速入口检查两段停车分支，验证其能在不足半秒的等速视距内停稳。 */
void testCruiseStop() {
    const Settings settings;
    Request stop;
    stop.sample = scene(start_s);
    stop.generation = 1;
    stop.switch_s = start_s;
    stop.head.col(Location) = stop.sample->position_m;
    stop.head.col(Speed) = settings.cruise_m_s * Position::UnitX();
    const auto backup = brake(stop, settings);
    require(backup && backup->ends_s.size() == 2, "expected two-piece stopping branch");

    // 复现长距离回程的短预警窗口，距离按恒速运动估计，只用于该直线回归。
    constexpr double warning_s = 0.47;
    const auto terminal = backup->evaluate(start_s + backup->ends_s.back());
    const double distance_m = (terminal.col(Location) - stop.head.col(Location)).norm();
    require(distance_m < settings.cruise_m_s * warning_s, "long braking distance");
    require(terminal.rightCols(State::ColsAtCompileTime - Speed).norm() < 1e-7, "nonzero stop");
    require((backup->evaluate(start_s) - stop.head).norm() < 1e-7, "braking discontinuity");
}

/** @brief 冻结仿真时刻等待异步求解返回，不让主机调度决定仿真截止时间。
 * @param[in,out] controller 单线程控制实例。
 * @param sample 同一地图与里程计。
 * @param now_s 固定 ROS 秒。
 */
void collectJob(Navigation &controller, const Sample &sample, double now_s) {
    const auto deadline = Clock::now() + std::chrono::seconds(2);
    while (controller.status().planning && Clock::now() < deadline) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        controller.tick(sample, now_s);
    }
    require(Clock::now() < deadline, "worker timeout");
}

/** @brief 验证远端阻塞后可多次失败，旧轨保持至预定停车时刻，持续阻塞不推迟制动。 */
void testDelayedStop() {
    auto settings = narrowLimits();
    settings.lead_s = 0.1;
    Navigation controller(settings);
    const auto first = scene(start_s);
    controller.setGoal(target_m);
    controller.tick(first, start_s);
    collectJob(controller, first, start_s);
    const double launch_s = start_s + settings.lead_s;
    controller.tick(first, launch_s);
    const auto original = controller.status().executing;
    require(original && original->route.final, "no committed leg");

    // 通道被切断，规划器找不到前向进展，但近端仍能安全制动。
    const auto hit = scene(launch_s, true);
    controller.tick(hit, launch_s);
    const auto backup = controller.status().backup;
    require(backup && backup->start_s > launch_s + settings.lead_s, "premature brake");
    collectJob(controller, hit, launch_s);
    controller.tick(hit, launch_s + handoff_guard_s);
    const auto &status = controller.status();
    require(status.executing == original && status.urgent_attempts >= 2 &&
            status.rejected > 0 && !status.brakes, "retry lost active leg");

    // 从原轨迹生成同戳反馈，再跨过预定切换点。没有新地图也必须切换。
    const double due_s = backup->start_s;
    const double before_s = due_s - control_period_s;
    auto measured = std::make_shared<mapping::planning::MapSample>(*scene(before_s, true));
    const State expected = original->evaluate(before_s);
    measured->position_m = expected.col(Location);
    measured->velocity_m_s = expected.col(Speed);
    controller.tick(measured, before_s);
    require(status.executing == original && status.backup == backup, "brake deadline shifted");
    const auto output = controller.tick(measured, due_s);
    require(output && status.executing == backup && status.brakes == 1 && !status.revoked &&
            (original->evaluate(due_s) - *output).norm() < 1e-7, "brake lost continuity");
}

/** @brief 旧轨远端突发命中时，已经等候接管且避开命中的新目标轨迹仍应优先执行。 */
void testPendingHandoff() {
    auto settings = narrowLimits();
    Navigation controller(settings);
    const auto first = scene(start_s);
    controller.setGoal(target_m);
    controller.tick(first, start_s);
    collectJob(controller, first, start_s);
    const double launch_s = start_s + settings.lead_s;
    controller.tick(first, launch_s);

    // 在同一条窄通道内提前更换目标，保证新终点在阻塞区之前。
    controller.setGoal(Position(2.5, 0.5, 0.5));
    controller.tick(first, launch_s);
    collectJob(controller, first, launch_s);
    const auto pending = controller.status().scheduled;
    require(pending && pending->route.final, "retarget was not scheduled");
    auto hit = scene(launch_s, true);
    controller.tick(hit, launch_s);
    require(controller.status().hazard && controller.status().scheduled == pending,
            "valid pending leg overwritten");
    controller.tick(hit, pending->start_s);
    const auto &status = controller.status();
    require(status.executing == pending && status.recoveries == 1 && !status.brakes && !status.revoked,
            "prefix handoff failed");
}

/** @brief 若当前机体已落入新增占据区域，任何停车轨都不应获得执行许可。 */
void testEmergency() {
    auto settings = narrowLimits();
    Navigation controller(settings);
    const auto sample = scene(start_s);
    controller.setGoal(target_m);
    controller.tick(sample, start_s);
    collectJob(controller, sample, start_s);
    const double launch_s = start_s + settings.lead_s;
    controller.tick(sample, launch_s);
    const auto active = controller.status().executing;
    require(active && active->route.final, "missing emergency test leg");

    // 将一次新命中放在执行参考自身，检查故障不会被后续空闲帧自动解除。
    const double mid_s = launch_s + active->ends_s.back() / 2.0;
    auto blocked = std::make_shared<mapping::planning::MapSample>(*scene(mid_s, true));
    blocked->position_m = active->evaluate(mid_s).col(Location);
    blocked->velocity_m_s = active->evaluate(mid_s).col(Speed);
    require(!controller.tick(blocked, mid_s), "issued invalid reference");
    const auto &status = controller.status();
    require(status.phase == Phase::Fault && status.emergencies == 1 && status.revoked == 1 &&
            !status.executing && !status.backup, "unverified emergency recovery");
    require(!controller.tick(scene(mid_s), mid_s) && status.phase == Phase::Fault, "fault not latched");
    controller.setGoal(sample->position_m);
    require(status.goal_m && *status.goal_m == target_m && !controller.resetFault(blocked, mid_s),
            "fault bypassed by click or stale data");
    const double reset_s = mid_s + settings.lead_s;
    require(controller.resetFault(scene(reset_s), reset_s) && !status.goal_m &&
            status.phase == Phase::WaitGoal, "explicit reset failed");
}

/** @brief 验证旧请求失效、静止确认、暂停取消和地图看门狗。 */
void testSupervisor() {
    auto settings = narrowLimits();
    Navigation controller(settings);
    const auto sample = scene(start_s);
    controller.setGoal(target_m);
    controller.tick(std::make_shared<mapping::planning::MapSample>(), start_s);
    require(controller.status().phase == Phase::WaitInput, "missing view");
    controller.tick(scene(start_s, false, false), start_s);
    require(controller.status().phase == Phase::WaitInput, "velocity required");
    controller.tick(sample, start_s);
    require(controller.status().planning, "async planning");
    controller.pause(true);
    controller.tick(sample, start_s);
    require(controller.status().phase == Phase::Paused, "pause");
    controller.pause(false);
    controller.setGoal(sample->position_m);
    controller.tick(sample, start_s);
    require(controller.status().phase == Phase::Settling, "retarget");

    // 禁止用控制轮询代替两次实测。到达后保持目标，撤销才回到等待。
    controller.tick(sample, start_s + settings.timeout_s);
    require(controller.status().phase == Phase::Settling, "repeated frame");
    const double arrived_s = start_s + settings.settle_s;
    controller.tick(scene(arrived_s), arrived_s);
    require(controller.status().phase == Phase::Arrived && controller.status().sequence == 0, "stale result");
    const auto generation = controller.status().generation;
    controller.setGoal(sample->position_m);
    controller.tick(scene(arrived_s), arrived_s);
    require(controller.status().generation == generation + 1 && controller.status().phase == Phase::Settling,
            "arrived goal cannot be issued twice");
    controller.cancel();
    controller.tick(scene(arrived_s), arrived_s);
    require(controller.status().phase == Phase::WaitGoal, "cancel");
    controller.tick(nullptr, arrived_s);
    require(controller.status().phase == Phase::WaitInput, "missing stream");
    controller.tick(sample, start_s);
    require(controller.status().phase == Phase::Fault, "clock reversal");
}

}  // namespace

/** @brief 无 ROS master 的闭环组件回归。
 * @return 所有复核通过返回零，异常返回一。
 */
int main() {
    try {
        testTrajectory();
        testCruiseStop();
        testSupervisor();
        testDelayedStop();
        testPendingHandoff();
        testEmergency();
        return 0;
    } catch (const std::exception &error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
