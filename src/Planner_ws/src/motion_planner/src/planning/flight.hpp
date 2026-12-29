#pragma once

#include "frontend/search/local_route.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <boundary_mapping/map_sample.hpp>
#include <memory>

namespace motion_planner::navigation {

using Sample = std::shared_ptr<const mapping::planning::MapSample>;
using State = Eigen::Matrix<double, 3, 4>;
enum Derivative { Location, Speed, Acceleration, Jerk };
constexpr int degree = mapping::planning::septic_degree;
constexpr double time_weight = 10.0;
constexpr double ns_per_s = 1e9;
constexpr double control_period_s = 0.01;
constexpr double handoff_guard_s = 2.0 * control_period_s;

struct Settings {
    SearchOptions search;
    bool variable_exit = true;
    bool incremental_schedule = true;
    int pilot_steps = 16;
    int polish_steps = 56;
    int job_solve_limit = 4;
    int channel_limit = 3;
    int solve_limit = 2;
    double switch_gain = 0.04;
    double reuse_m = 7.5;
    double cruise_m_s = 5.7;
    double max_speed_m_s = 6.0;
    double max_acceleration_m_s2 = 10.0;
    double max_jerk_m_s3 = 60.0;
    double snap_weight = 1e-5;
    double half_extent_m = 0.2;
    double search_margin_m = 0.14;
    double evidence_s = 8.0;
    double timeout_s = 0.5;
    double lead_s = 0.10;
    double replan_s = 0.10;
    double settle_s = 0.5;
    double tolerance_m = 0.15;
    double tolerance_m_s = 0.1;
    double tracking_m = 0.25;
    double click_height_m = 2.0;

    /** @brief 校验静态仿真的时域、引导长度与机体约束。
     * @return 时间预算有序且所有限值有限为真。
     */
    bool isValid() const {
        const auto positive = [](double value) { return std::isfinite(value) && value > 0.0; };
        return pilot_steps > 0 && polish_steps > pilot_steps && polish_steps <= 200 &&
               job_solve_limit >= solve_limit && channel_limit >= 1 && solve_limit >= 1 && solve_limit <= channel_limit &&
               switch_gain >= 0 && switch_gain < 1 && positive(max_speed_m_s) && positive(max_acceleration_m_s2) && positive(max_jerk_m_s3) &&
               positive(snap_weight) && positive(cruise_m_s) && cruise_m_s <= max_speed_m_s && std::isfinite(reuse_m) && reuse_m >= 0 &&
               std::isfinite(search_margin_m) && search_margin_m >= 0 &&
               search.isValid() && positive(half_extent_m) && positive(timeout_s) &&
               positive(evidence_s) && evidence_s > timeout_s + lead_s && lead_s > handoff_guard_s &&
               evidence_s < std::numeric_limits<std::uint32_t>::max() && positive(replan_s) &&
               replan_s >= lead_s && positive(settle_s) && positive(tolerance_m) &&
               positive(tolerance_m_s) && positive(tracking_m) && std::isfinite(click_height_m);
    }
};

/** @brief 通过 de Casteljau 取右段，裁剪和安全检查共用相位定义。
 * @param polygon 世界系七次控制多边形，复制后计算。
 * @param phase 归一化切点，范围 [0,1]。
 * @return 新参数域上的控制点，单位米。
 */
mapping::planning::SepticPiece rightPolygon(mapping::planning::SepticPiece polygon, double phase);

struct Flight;
using Plan = std::shared_ptr<const Flight>;

/** 同目标下的有界局部图，每条链由可见边和可选的认证凸域组成，结点使用世界坐标。 */
struct Passage {
    std::uint64_t id = 0;
    double seen_s = 0;
    Route route;

    /** @brief 检查引导链是否可参与重连，未膨胀链不具执行许可。
     * @return 身份和 ROS 时刻有效且至少有一条边时为真。
     */
    bool isValid() const {
        return id && seen_s > 0 && std::isfinite(seen_s) && route.guide_m.size() >= 2;
    }
};

struct ChannelMemory {
    std::uint64_t generation = 0;
    std::uint64_t next_id = 1;
    std::optional<double> explored_s;
    std::vector<Passage> paths;

    /** @brief 检查跨帧编号和可选探索时刻，内容仅用作种子。
     * @return 身份计数有效且所有分支均非空时为真。
     */
    bool isValid() const {
        return next_id && (!explored_s || std::isfinite(*explored_s)) &&
            std::all_of(paths.begin(), paths.end(), [](const Passage &path) { return path.isValid(); });
    }
};

struct Request {
    ChannelMemory memory;
    bool refine_final = false;
    Plan previous;
    std::optional<double> reuse_until_s;
    Sample sample;
    State head = State::Zero();
    Position goal_m = Position::Zero();
    double switch_s = 0.0;
    std::uint64_t generation = 0;
    std::uint64_t parent = 0;
    Clock::time_point deadline;

    /** @brief 检查单任务的地图、未来边界及绝对 ROS 切换秒。
     * @return 所有边界有限、地图与任务有效时为真。
     */
    bool isValid() const {
        const bool valid_refinement = !refine_final || (previous && !reuse_until_s);
        return memory.isValid() && (memory.paths.empty() || generation == memory.generation) &&
               valid_refinement && (!previous || (parent > 0 && (!reuse_until_s || std::isfinite(*reuse_until_s)))) &&
               sample && sample->isValid() && generation > 0 && head.allFinite() &&
               goal_m.allFinite() && std::isfinite(switch_s) && switch_s >= sample->view->stampNs() / ns_per_s;
    }
};

/** 已证实的安全前缀及其后首个无法证实的区间，均为 ROS 绝对秒。 */
struct Forecast {
    Verdict verdict = Verdict::Indeterminate;
    double clear_until_s = 0.0;
    double interval_end_s = 0.0;

    /** @brief 检查前缀与不确定区间的时序。
     * @return 时间有限、有序且安全结论不带剩余区间时为真。
     */
    bool isValid() const {
        return std::isfinite(clear_until_s) && std::isfinite(interval_end_s) &&
               clear_until_s <= interval_end_s &&
               (verdict != Verdict::Clear || clear_until_s == interval_end_s);
    }
};

/** @brief 优化预备停车的分离时刻和停点，保留可行解析回退。
 * @param job 冻结父轨和当前地图，switch_s 为允许分离的最早 ROS 秒。
 * @param settings 本次导航硬限。
 * @return 同父轨的完整已证停车分支，无法证明则为空。
 */
Plan prepareStop(const Request &job, const Settings &settings);

struct Flight {
    using Polynomial = Eigen::Matrix<double, degree + 1, 3>;
    // 制动段的盒仅标识地图定义域，整条制动曲线须另行通过连续扫掠，不参与走廊复用。
    Route route;
    std::vector<Polynomial> coefficients;
    std::vector<mapping::planning::SepticPiece> polygons;
    std::vector<double> ends_s;
    double start_s = 0.0;
    std::uint64_t generation = 0;
    std::uint64_t parent = 0;
    // 同目标重连继承分支身份，制动不参与通道编号。
    std::uint64_t channel_id = 0;
    int iterations = 0;
    int reused_edges = 0;
    int reused_boxes = 0;
    bool braking = false;
    // 仅供调度，随提交冻结。最新地图上的放行仍由连续扫掠决定。
    bool extra_clearance = false;
    double exit_speed_m_s = 0;
    bool optimized_stop = false;
    // 不可变的主动备份，不携带父轨引用。新地图重验后才允许将其锁为待切换制动。
    Plan prepared;

    /** @brief 检查已通过优化器硬复核的不可变七次轨迹的时域与分段。
     * @return 每段均有有序时间、系数与走廊时为真。
     */
    bool isValid() const;
    /** @brief 对轨迹按真实秒数求值，域外夹持到最近端点。
     * @param stamp_s ROS 绝对秒，必须有限。
     * @return 世界系位置及一至三阶时间导数，单位 m、m/s、m/s²、m/s³。
     */
    State evaluate(double stamp_s) const;
    /** @brief 相对时间直接取样，避免大绝对时戳损失结点精度。
     * @param offset_s 相对于 start_s 的秒数，域外夹持到端点。
     * @return 世界系 PVAJ，各列为米及其逐阶物理导数。
     */
    State evaluateOffset(double offset_s) const;

    /** @brief 采样分离时刻的世界系 snap，单位 m/s⁴。
     * @param offset_s 父轨相对秒，内部结点取右极限。
     * @return 四阶导数，轨迹只读，可并发调用。
     */
    Position snap(double offset_s) const;
    /** @brief 按段采样估算切换点至终点的剩余弧长，仅用于择优，不作为安全判定。
     * @param switch_s 未来 ROS 绝对时间（秒），早于起点时取全程。
     * @return 剩余弧长估计值（米），超过终点时返回零。
     */
    double remainingLengthM(double switch_s) const;
    /** @brief 在新地图上仅对尚未执行的曲线逐段连续复核。
     * @param map 当前冻结快照。
     * @param settings 机体和证据配置。
     * @param now_s ROS 绝对秒。
     * @return 每段都覆盖至其结束时刻才为 Clear，缺证与碰撞分开报告。
     */
    Verdict review(const MapView &map, const Settings &settings, double now_s) const;
    /** @brief 按时间二分首个未通过的连续扫掠区间，失败上界不作为精确碰撞时刻。
     * @param map 本周期冻结快照。
     * @param settings 机体半边长和证据寿命。
     * @param now_s ROS 绝对秒，只认证剩余曲线。
     * @return 已验证前缀终点及下一小段的复核结论，缺证不能放行。
     */
    Forecast forecast(const MapView &map, const Settings &settings, double now_s) const;

    /** @brief 对上一版同轨同参数已完整放行的余段只复核受影响凸包。
     * @param map 新冻结快照。
     * @param settings 安全包络与证据寿命，全程不可变。
     * @param now_s 单调 ROS 秒，不能早于原先认证起点。
     * @param prior 已证明本曲线的快照，非所有权借用至返回，空时全查。
     * @param[out] reused 继承正证明的段数。
     * @return 已验证时间边界，无法放行时保守二分。
     */
    Forecast updateForecast(const MapView &map, const Settings &settings, double now_s,
                            const MapView *prior, int &reused) const;
};

enum class Outcome { Ready, KeptActive, SearchFailed, SeedFailed, Infeasible, Unverified, Late, Error };

/** 单条候选独立统计，步数从零初值开始。 */
struct Trial {
    int pieces = 0;
    int steps = 0;
    int evaluations = 0;
    std::optional<int> first_clear;
    std::optional<int> best_step;
    std::string stop;
    std::string source;
    bool certified = false;
    bool selected = false;
    double solve_ms = 0;

    /** @brief 检查最优步和首次硬验证的时间顺序。
     * @return 计数、耗时与选择结果一致时为真。
     */
    bool isValid() const {
        return pieces > 0 && steps >= 0 && evaluations >= 0 && solve_ms >= 0 &&
               (!first_clear || (*first_clear >= 0 && *first_clear <= steps)) &&
               (!best_step || (first_clear && *best_step >= *first_clear && *best_step <= steps)) &&
               (!selected || certified) && (!certified || best_step.has_value());
    }
};

/** 单个后台作业内累计的各阶段墙钟耗时，含失败和冷启动重试。 */
struct Stages {
    std::vector<Trial> trials;
    double reuse_ms = 0.0;
    double search_ms = 0.0;
    double corridor_ms = 0.0;
    double guide_ms = 0.0;
    double solve_ms = 0.0;
    double verify_ms = 0.0;
    double backup_ms = 0.0;
    double guide_length_m = 0.0;
    double reused_m = 0.0;
    double selection_ms = 0;
    bool explored = false;
    bool carry_verified = false;
    bool kept_after_failure = false;
    int warm_solves = 0;
    int candidates = 0;
    int shared_regions = 0;
    int historical_regions = 0;
    int reconnected = 0;
    int feasible = 0;
    int backup_pieces = 0;
    double exit_speed_m_s = 0;
    bool optimized_stop = false;
    int comparisons = 0;
    int reroutes = 0;
    int pruned = 0;
    int evaluations = 0;
    int iterations = 0;
    int solves = 0;

    /** @brief 检查各阶段耗时和求解器计数。
     * @return 计数非负且无非法计时为真。
     */
    bool isValid() const {
        for (const auto &trial : trials) {
            if (!trial.isValid()) {
                return false;
            }
        }
        const double sum = reuse_ms + search_ms + corridor_ms + guide_ms + solve_ms + verify_ms + backup_ms;
        return std::isfinite(exit_speed_m_s) && exit_speed_m_s >= 0 &&
               std::isfinite(sum + selection_ms) && selection_ms >= 0 && candidates >= 0 &&
               (!kept_after_failure || carry_verified) && warm_solves >= 0 && warm_solves <= solves &&
               shared_regions >= 0 && feasible >= 0 && feasible <= solves && reuse_ms >= 0 && search_ms >= 0 && corridor_ms >= 0 &&
               guide_ms >= 0 && solve_ms >= 0 && verify_ms >= 0 &&
               comparisons >= reroutes && reroutes >= 0 && pruned >= 0 &&
               backup_ms >= 0 && backup_pieces >= 0 && std::isfinite(guide_length_m) &&
               guide_length_m >= reused_m && reused_m >= 0 && evaluations >= 0 && iterations >= 0 && solves >= 0;
    }
};

/** 后台只携带几何和采样，不保留整棵父轨或地图。 */
struct ChannelView {
    Path guide_m;
    Path curve_m;
    std::vector<Polytope> regions;
    std::optional<double> cost_s;
    bool selected = false;
    bool switches = false;

    /** @brief 诊断中只有本帧通过硬验证的候选才有曲线及等效秒数。
     * @return 计划、引导与评价相符时为真。
     */
    bool isValid() const {
        return guide_m.size() >= 2 && (!selected || cost_s) &&
               (cost_s ? std::isfinite(*cost_s) && curve_m.size() >= 2 : curve_m.empty());
    }
};

struct Result {
    ChannelMemory memory;
    std::vector<ChannelView> channels;
    Stages stages;
    Plan flight;
    Outcome outcome = Outcome::Error;
    double elapsed_ms = 0.0;

    /** @brief 核对后台规划与可选轨迹的一致性。
     * @return 仅成功状态持有有效曲线，且单调耗时合法时为真。
     */
    bool isValid() const {
        return stages.isValid() && elapsed_ms >= 0 && std::isfinite(elapsed_ms) &&
               (flight ? outcome == Outcome::Ready && flight->isValid() : outcome != Outcome::Ready);
    }
};

/** @brief 在冻结快照上搜索、绑定时长并生成可静止停车的七次样条。
 * @param job 独立规划请求，首端取自已执行轨迹或静止里程计。
 * @param settings 只读配置，调用期间有效。
 * @return 带诊断的候选，调用方提交前仍须按最新地图与执行世代复核。
 */
Result plan(const Request &job, const Settings &settings);

/** @brief 后段失效时在候选切换点生成同 PVAJ 的短程停车轨，限静态仿真。
 * @param job 即刻或未来起效的停车请求。
 * @param settings 物理硬限制和地图证据预算。
 * @return 通过运动学与最新地图全段复核的独立计划，无证实停车轨时为空。
 */
Plan brake(const Request &job, const Settings &settings);

/** @brief 在单段和双段停车无法容纳时，尝试连续梯形 jerk 的紧凑停车。
 * @param job 当前分离时刻与世界系 PVAJ，使用本周期冻结的地图。
 * @param settings 实体及运动硬限。
 * @return 完整扫掠和各阶物理凸包均通过才返回只读停车轨，失败为空。
 */
Plan jerkStop(const Request &job, const Settings &settings);

/** @brief 在常规停车分支全部失效后，从当前参考状态尝试有限个偏移停车点。
 * @param job 同一控制周期的世界系 PVAJ、ROS 切换时间和只读快照。
 * @param settings 机体、证据和运动硬限制，仅静态仿真。
 * @return 通过全程复核的停车轨共享所有权，起点缺证或所有候选失败时为空。
 */
Plan offsetBrake(const Request &job, const Settings &settings);

}  // namespace motion_planner::navigation
