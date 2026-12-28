#include "planning/flight.hpp"
#include "optimization/geometry/hull.hpp"
#include <algorithm>

namespace motion_planner::navigation {
namespace {

/** @brief 在恒定 snap 下积分线性 jerk，低阶幂基补零后与七次执行器共用时钟。
 * @param[in,out] flight 当前线程独占的停车轨，失败时丢弃全部试探。
 * @param[in,out] state 世界系 PVAJ，成功时推进到段末。
 * @param end_jerk 世界系段末 jerk（米每秒三次方）。
 * @param span_s 本段正时长（秒）。
 * @param settings 已校验运动硬限。
 * @return 速度、加速度与 jerk 的全部 Bernstein 控制点均在限内时写入并返回真。
 */
bool append(Flight &flight, State &state, const Position &end_jerk, double span_s, const Settings &settings) {
    if (!(span_s > 0) || !state.allFinite() || !end_jerk.allFinite()) {
        return false;
    }
    const Position velocity = state.col(Speed);
    const Position acceleration = state.col(Acceleration);
    const Position jerk = state.col(Jerk);

    // jerk 为一次，加速度为二次，速度为三次。逐阶积分得到物理 Bernstein 控制点。
    const Position middle_accel = acceleration + jerk * (span_s / 2);
    const Position end_accel = middle_accel + end_jerk * (span_s / 2);
    const Position first_speed = velocity + acceleration * (span_s / 3);
    const Position second_speed = first_speed + middle_accel * (span_s / 3);
    const Position end_speed = second_speed + end_accel * (span_s / 3);
    const double peak_speed = std::max({velocity.norm(), first_speed.norm(), second_speed.norm(), end_speed.norm()});
    const double peak_accel = std::max({acceleration.norm(), middle_accel.norm(), end_accel.norm()});
    if (peak_speed > settings.max_speed_m_s || peak_accel > settings.max_acceleration_m_s2 ||
        std::max(jerk.norm(), end_jerk.norm()) > settings.max_jerk_m_s3) {
        return false;
    }

    // 归一化幂基逐项乘以物理时长的对应次幂，下一段继承同一末端状态。
    constexpr int snap = Jerk + 1;
    auto &block = flight.coefficients.emplace_back();
    block.setZero();
    block.row(Location) = state.col(Location).transpose();
    block.row(Speed) = velocity.transpose() * span_s;
    block.row(Acceleration) = acceleration.transpose() * (span_s * span_s / 2);
    block.row(Jerk) = jerk.transpose() * (std::pow(span_s, Jerk) / 6);
    block.row(snap) = (end_jerk - jerk).transpose() * (std::pow(span_s, Jerk) / 24);
    state.col(Location) = block.colwise().sum().transpose();
    state.col(Speed) = end_speed;
    state.col(Acceleration) = end_accel;
    state.col(Jerk) = end_jerk;
    flight.route.guide_m.push_back(state.col(Location));
    const double previous_s = flight.ends_s.empty() ? 0 : flight.ends_s.back();
    flight.ends_s.push_back(previous_s + span_s);
    return true;
}

/** @brief 以对称梯形 jerk 在两种加速度之间过渡，首末 jerk 为零。
 * @param[in,out] flight 独占的临时七次轨迹。
 * @param[in,out] state 世界系起始 PVAJ，失败后不可复用。
 * @param target 世界系目标加速度（米每秒平方）。
 * @param span_s 过渡秒数，严格大于两倍控制周期。
 * @param settings 物理硬限。
 * @return 三个连续阶段均通过导数凸包验证时为真。
 */
bool transition(Flight &flight, State &state, const Position &target, double span_s, const Settings &settings) {
    const Position peak = (target - state.col(Acceleration)) / (span_s - control_period_s);
    return append(flight, state, peak, control_period_s, settings) &&
           append(flight, state, peak, span_s - 2 * control_period_s, settings) &&
           append(flight, state, Position::Zero(), control_period_s, settings);
}

}  // namespace

Plan jerkStop(const Request &job, const Settings &settings) {
    if (!job.isValid() || !settings.isValid()) {
        return {};
    }
    auto flight = std::make_shared<Flight>();
    flight->generation = job.generation;
    flight->parent = job.parent;
    flight->start_s = job.switch_s;
    flight->braking = true;
    flight->route.guide_m.push_back(job.head.col(Location));

    // 首先消退已有 jerk。两段对称过渡的速度增量等于首末加速度平均值乘时长。
    State state = job.head;
    if (!append(*flight, state, Position::Zero(), control_period_s, settings)) {
        return {};
    }
    constexpr double interior = 0.999;
    const double acceleration = interior * settings.max_acceleration_m_s2;
    const double jerk = interior * settings.max_jerk_m_s3;
    const double rise_s = (acceleration + state.col(Acceleration).norm()) / jerk + control_period_s;
    const double release_s = acceleration / jerk + control_period_s;
    if (std::min(rise_s, release_s) <= 2 * control_period_s) {
        return {};
    }

    // 先消去入口加速度引入的速度向量，再沿合成反方向减速。低速时缩小峰值，无需恒减速段。
    const Position impulse = state.col(Speed) + state.col(Acceleration) * (rise_s / 2);
    const double ramps_s = (rise_s + release_s) / 2;
    const double hold_s = std::max(0.0, impulse.norm() / acceleration - ramps_s);
    const Position target = -impulse / (ramps_s + hold_s);
    if (!transition(*flight, state, target, rise_s, settings) ||
        (hold_s > 0 && !append(*flight, state, Position::Zero(), hold_s, settings)) ||
        !transition(*flight, state, Position::Zero(), release_s, settings)) {
        return {};
    }

    // 仅以完整地图扫掠授权，绝不因动力学可停而越过未证实的空间。
    constexpr double stop_tolerance = 1e-8;
    if (state.rightCols(State::ColsAtCompileTime - Speed).cwiseAbs().maxCoeff() > stop_tolerance) {
        return {};
    }
    const auto &map = *job.sample->view;
    flight->route.raw_m = flight->route.guide_m;
    flight->route.regions.assign(flight->ends_s.size(), Polytope{map.bounds(), {}});
    const optimization::Operators extraction(degree, optimization::Position, 0);
    for (const auto &block : flight->coefficients) {
        const optimization::Points polygon = extraction.tree.front() * block;
        auto &controls = flight->polygons.emplace_back();
        for (int row = 0; row <= degree; ++row) {
            controls[row] = polygon.row(row).transpose();
        }
    }
    if (!flight->isValid() || flight->review(map, settings, job.switch_s) != Verdict::Clear) {
        return {};
    }
    return flight;
}

}  // namespace motion_planner::navigation
