#include "runtime/navigation.hpp"
#include "line_scene.hpp"
#include <iostream>

namespace {
using namespace motion_planner::navigation;
constexpr double start_s = 1000.0;
const Position target_m(4.5, 0.5, 0.5);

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
    Settings settings;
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
    const double join_s = job.switch_s + flight.ends_s.back() / 3.0;
    job.head = flight.evaluate(join_s);
    job.switch_s = join_s;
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
    const auto safe = brake(job, settings);
    require(safe && safe->braking && (safe->evaluate(join_s) - job.head).norm() < tolerance, "brake join");
}

/** @brief 验证旧请求失效、静止确认、暂停取消和地图看门狗。 */
void testSupervisor() {
    Settings settings;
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
        testSupervisor();
        return 0;
    } catch (const std::exception &error) {
        std::cerr << error.what() << std::endl;
        return 1;
    }
}
