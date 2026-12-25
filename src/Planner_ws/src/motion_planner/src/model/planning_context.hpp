#pragma once

#include <boundary_mapping/map_sample.hpp>
#include <algorithm>
#include <chrono>
#include <functional>
#include <vector>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>

namespace motion_planner {

using mapping::planning::MapSample;
using mapping::planning::Position;
using Clock = std::chrono::steady_clock;

/** 全部时间预算为正时长，静态检查以地图版本到期时刻作为最晚查询时间。 */
struct Options {
    std::uint64_t map_timeout_ns = 0;
    std::uint64_t evidence_age_ns = 0;
    double half_extent_m = 0;
    double padding_m = 0;

    /** @brief 检查已转换到世界米和纳秒的参数。
     * @return 包络及走廊余量为正，证据可覆盖一次地图授权周期时为真。
     */
    bool isValid() const {
        return map_timeout_ns > 0 && evidence_age_ns >= map_timeout_ns &&
               std::isfinite(half_extent_m) && half_extent_m > 0 &&
               std::isfinite(padding_m) && padding_m > 0;
    }
};

/** 只在仿真入口启用的三维初始目标与独立二维点击高度。 */
struct SimulationGoals {
    std::optional<Position> initial_m;
    std::optional<double> click_height_m;
};

/** 固定一个目标和一个采样版本，不借用 ROS 消息或可变规划状态。 */
struct PlanningContext {
    std::shared_ptr<const MapSample> sample;
    Position goal_m = Position::Zero();
    std::uint64_t generation = 0;
    Options options;

    /** @brief 验证快照、任务身份和世界系目标，防止计算到期时刻溢出。
     * @return 可独立执行一次预览查询时为真。
     */
    bool isValid() const {
        if (!sample || !sample->isValid() || !options.isValid()) {
            return false;
        }
        const auto last_start_ns = std::numeric_limits<std::uint64_t>::max() - options.map_timeout_ns;
        return sample->view->stampNs() <= last_start_ns && generation > 0 && goal_m.allFinite();
    }
};

enum class Phase { WaitInput, Idle, Checking, Preview, Blocked, Unverified, Paused, Fault };

/** 已通过运动学及冻结地图复核的仿真候选，采样时刻相对该候选起点。 */
struct PreviewPath {
    std::vector<Position> samples_m;
    std::vector<double> elapsed_s;
    std::vector<Position> guide_m;
    std::vector<mapping::planning::Box> boxes;
    int iterations = 0;
    int evaluations = 0;
    int factorizations = 0;

    /** @brief 检查显示数据与引导、走廊拓扑一致，时间戳从零单调增长。
     * @return 采样和每段空间范围合法时为真，不包含版本授权。
     */
    bool isValid() const {
        const auto finite = [](const Position &point) { return point.allFinite(); };
        return iterations >= 0 && evaluations > 0 && factorizations >= 0
            && guide_m.size() == boxes.size() + 1 && !boxes.empty()
            && samples_m.size() == elapsed_s.size() && samples_m.size() >= guide_m.size()
            && elapsed_s.front() == 0.0
            && std::all_of(elapsed_s.begin(), elapsed_s.end(), [](double time) { return std::isfinite(time); })
            && std::adjacent_find(elapsed_s.begin(), elapsed_s.end(), std::greater_equal<double>()) == elapsed_s.end()
            && std::all_of(guide_m.begin(), guide_m.end(), finite)
            && std::all_of(samples_m.begin(), samples_m.end(), finite)
            && std::all_of(boxes.begin(), boxes.end(), [](const auto &box) { return box.isValid(); });
    }
};

struct PreviewDecision {
    mapping::planning::Verdict verdict = mapping::planning::Verdict::Indeterminate;
    std::shared_ptr<const PreviewPath> trajectory;
};

// 单作业线程持有的策略，输入只读，输出必须拥有独立快照。
using PreviewTask = std::function<PreviewDecision(const PlanningContext &)>;

/** 仅供观察的当前任务状态，无执行许可。 */
struct Report {
    Phase phase = Phase::WaitInput;
    std::uint64_t generation = 0;
    std::shared_ptr<const MapSample> sample;
    std::optional<Position> goal_m;
    std::shared_ptr<const PreviewPath> trajectory{};

    /** @brief 判断是否具备完整的静态预览上下文。
     * @return 报告持有有效样本且目标有效，或未提交目标时为真。
     */
    bool isValid() const {
        if (phase == Phase::Preview && (!goal_m || !sample)) {
            return false;
        }
        return (!sample || sample->isValid()) && (!goal_m || goal_m->allFinite());
    }
};

} // namespace motion_planner
