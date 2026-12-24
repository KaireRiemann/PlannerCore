#pragma once

#include "model/planning_context.hpp"
#include "optimization/geometry/verify.hpp"
#include "optimization/parameterization/continuation.hpp"

namespace motion_planner::verification {

enum class Preview { Clear, Stale, Discontinuous, Limit, Blocked, Unverified };
enum class Purpose { Main, Stop };

struct Window {
    std::uint64_t switch_ns = 0;
    std::uint64_t latest_brake_ns = 0;
    std::size_t split_budget = 0;
    int limit_depth = 0;

    /** @brief 检查同一 ROS 时间轴上的候选起点与制动截止点。
     * @return 切换时间合法且复核预算非负时为真。
     */
    bool isValid() const {
        return switch_ns > 0 && switch_ns <= latest_brake_ns && limit_depth >= 0;
    }
};

/** @brief 调用者在读取最新快照和任务世代的同一临界区内检查预览是否仍适用。
 * @param job 求解开始时持有的应用层请求。
 * @param latest 当前最新请求，必须与 job 共享同一不可变地图对象。
 * @param window 切换和最晚启动制动的绝对时刻（纳秒）。
 * @param now_ns 同一 ROS 时钟的复核时刻（纳秒）。
 * @return 同世代、同快照、未过期且未错过切换时刻时为真。
 */
inline bool current(const PlanningContext &job, const PlanningContext &latest, const Window &window,
                    std::uint64_t now_ns) {
    if (!job.isValid() || !latest.isValid() || !window.isValid() || job.generation != latest.generation
        || job.sample != latest.sample || now_ns > window.switch_ns || job.goal_m != latest.goal_m) {
        return false;
    }
    const auto stamp_ns = latest.sample->view->stampNs();
    return now_ns >= stamp_ns && window.switch_ns - stamp_ns <= latest.options.map_timeout_ns;
}

/** @brief 对当前请求重新生成并检查主轨或停车种子，不继承旧轨验证结果。
 * @param job 持有冻结地图和任务世代的作业。
 * @param latest 复核时获取的最新请求，采用其证据和包络配置。
 * @param window 绝对纳秒时间契约和每段地图预算。
 * @param now_ns ROS 复核时刻，展示前仍须用当前时刻再调用 current。
 * @param problem 新走廊、物理硬限值与接续边界，禁止传入过时的旧绑定。
 * @param candidate 候选的物理时长、内点和两端状态，按值持有且不借用求解缓存。
 * @param purpose 停车要求终端所有非位置导数为零。
 * @return 仅全部严格通过时为 Clear。越限、碰撞、过期和未证实单独返回，无控制权限。
 */
template<int Degree>
Preview review(const PlanningContext &job, const PlanningContext &latest, const Window &window,
               std::uint64_t now_ns, const optimization::Problem<Degree> &problem,
               const optimization::Continuation<Degree> &candidate, Purpose purpose) {
    if (!current(job, latest, window, now_ns)) {
        return Preview::Stale;
    }
    if (!problem.isValid() || !candidate.isValid() || candidate.seed.durations_s.size() != problem.guide.durations_s.size()) {
        return Preview::Unverified;
    }

    // 逐分量绝对误差，位置米，导数按对应秒次幂。按新请求的物理状态再生成。
    constexpr double join_tolerance = 1e-8;
    const auto derivatives = problem.tail.cols() - 1;
    if ((candidate.head - problem.head).cwiseAbs().maxCoeff() > join_tolerance
        || (candidate.tail - problem.tail).cwiseAbs().maxCoeff() > join_tolerance
        || (purpose == Purpose::Stop && !problem.tail.rightCols(derivatives).isZero(join_tolerance))) {
        return Preview::Discontinuous;
    }
    constexpr long double ns_per_s = 1e9L;
    const auto &times_s = candidate.seed.durations_s;
    const long double duration_ns = std::ceil(times_s.template cast<long double>().sum() * ns_per_s);
    const auto available_ns = std::numeric_limits<std::uint64_t>::max() - window.switch_ns;
    if (!(duration_ns > 0.0L && duration_ns < static_cast<long double>(available_ns))) {
        return Preview::Unverified;
    }

    // 整条候选使用同一最晚时刻。如果最后时刻已超出实测证据寿命，禁止沿用缓存许可。
    const auto end_ns = window.switch_ns + static_cast<std::uint64_t>(duration_ns);
    const auto &view = *latest.sample->view;
    const auto &options = latest.options;
    if (end_ns - view.stampNs() > options.evidence_age_ns) {
        return Preview::Stale;
    }
    typename optimization::Problem<Degree>::Curve curve;
    try {
        curve.generate(candidate.seed.points_m, problem.head, problem.tail, times_s);
    } catch (const std::invalid_argument &) {
        return Preview::Unverified;
    } catch (const std::runtime_error &) {
        return Preview::Unverified;
    }
    const auto &blocks = curve.normalizedCoefficients();
    const auto status = optimization::verify(problem, blocks, times_s, window.limit_depth);
    if (status != optimization::Check::Clear) {
        return status == optimization::Check::Violated ? Preview::Limit : Preview::Unverified;
    }

    // 地图模块独占连续判碰语义，控制点越出空闲区不能直接判碰。
    const mapping::planning::Query query{end_ns, options.evidence_age_ns, options.half_extent_m};
    const optimization::Operators extraction(Degree, optimization::Position, 0);
    for (const auto &block : blocks) {
        const optimization::Points polygon = extraction.tree.front() * block;
        std::array<optimization::Vector, Degree + 1> controls;
        for (optimization::Index row = 0; row < polygon.rows(); ++row) {
            controls[row] = polygon.row(row).transpose();
        }
        const auto verdict = view.checkMotion(controls, query, window.split_budget);
        if (verdict != mapping::planning::Verdict::Clear) {
            return verdict == mapping::planning::Verdict::Blocked ? Preview::Blocked : Preview::Unverified;
        }
    }
    return Preview::Clear;
}

}  // namespace motion_planner::verification
