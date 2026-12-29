#pragma once

#include "planning/flight.hpp"
#include <future>

namespace motion_planner::navigation {

enum class Phase { WaitInput, WaitGoal, Planning, Executing, Stopping, Paused, Recovery, GoalBlocked, Settling, Arrived, Fault };

/** 本周期的异步结果与安全检查计时。结果只在回收当帧发布一次。 */
struct Cycle {
    std::optional<Stages> completed;
    bool replan = false;
    bool urgent = false;
    bool reviewed = false;
    int reused_proofs = 0;
    double safety_ms = 0.0;
    double reserve_ms = 0.0;
    bool skipped = false;
    double rolling_worker_ms = 0;
    double rolling_ms = 0.0;
    bool refreshed = false;
    bool preempted = false;

    /** @brief 检查各阶段计时及作业标签。
     * @return 时间有限，预警作业来自执行轨且后台结果有效时为真。
     */
    bool isValid() const {
        return (!urgent || replan) && (!completed || completed->isValid()) &&
               std::isfinite(safety_ms) && std::isfinite(reserve_ms) &&
               safety_ms >= reserve_ms && reserve_ms >= 0;
    }
};

enum class FaultCause { None, Clock, NoSafeStop, Worker };

struct Status {
    FaultCause fault = FaultCause::None;
    Cycle cycle;
    State max_error = State::Zero();
    std::vector<ChannelView> channels;
    int channel_switches = 0;
    int reused_plans = 0;
    int reused_edges = 0;
    int reused_boxes = 0;
    Phase phase = Phase::WaitInput;
    Outcome last = Outcome::Ready;
    std::uint64_t generation = 0;
    std::uint64_t sequence = 0;
    int brakes = 0;
    int rejected = 0;
    int joins = 0;
    int searches = 0;
    int revoked = 0;
    double join_error = 0.0;
    double plan_ms = 0.0;
    bool planning = false;
    std::optional<Position> goal_m;
    Plan executing;
    Plan scheduled;
    Plan backup;
    std::optional<Forecast> hazard;
    int forecasts = 0;
    int reserves = 0;
    int urgent_attempts = 0;
    int replans = 0;
    int replacements = 0;
    int emergencies = 0;
    int recoveries = 0;

    /** @brief 校验任务诊断及累计切换次数。
     * @return 计数非负、耗时与接续误差有限时为真。
     */
    bool isValid() const {
        return channel_switches >= 0 && channel_switches <= replacements &&
               cycle.isValid() && max_error.allFinite() && reused_plans >= 0 &&
               reused_boxes >= 0 && reused_edges >= reused_boxes &&
               brakes >= 0 && rejected >= 0 && joins >= 0 && searches >= 0 && revoked >= 0 &&
               forecasts >= 0 && reserves >= 0 && urgent_attempts >= 0 && urgent_attempts <= replans &&
               replacements >= 0 && replacements <= replans && emergencies >= 0 && recoveries >= 0 &&
               (!hazard || hazard->isValid()) && (!backup || (backup->braking && backup->isValid())) &&
               std::isfinite(join_error) && std::isfinite(plan_ms) && plan_ms >= 0.0;
    }
};

/** 单执行线程独占，建图只传入不可变快照，后台作业不捕获本对象。 */
class Navigation {
    Settings settings_;
    Status status_;
    std::future<Result> job_;
    std::future<Result> retired_;
    std::shared_ptr<std::atomic_bool> cancellation_;
    struct TimedStop {
        Plan flight;
        double worker_ms = 0;
    };
    std::future<TimedStop> rolling_;
    Plan standby_;
    Clock::time_point launched_;
    double next_backup_s_ = 0;
    Plan previous_flight_;
    double odom_s_ = 0;
    Position measured_m_ = Position::Zero();

    /** @brief 取消过期作业，空闲时移入唯一回收槽，避免析构阻塞安全调度。 */
    void interrupt();
    /** @brief 提前补充将过期的停车机会，只有父序号和最新地图一致才允许使用。
     * @param now_s 监督时刻，绝对 ROS 秒。
     */
    void refreshBackup(double now_s);
    /** @brief 对同一任务的普通局部轨按进展、续航与地图事件调度。
     * @param active 已提交执行轨，调用时目标存在且仍能接续。
     * @param switch_s 公共接续时刻，ROS 秒。
     * @return 仅可延后普通优化时为真，不能跳过执行复核。
     */
    bool deferRenewal(const Flight &active, double switch_s) const;
    Sample last_;
    ChannelMemory memory_;
    std::optional<Position> anchor_m_;
    bool opening_ = false;
    std::optional<double> terminal_s_;

    /** @brief 判断旧轨起点至接力点的捷径是否本帧首次可见，不能代替安全认证。
     * @param sample 新到达的有效地图样本，只在控制线程借用。
     * @param now_s 单调 ROS 秒。
     * @return 同一接续状态在旧图未放行而新图可直达时为真。
     */
    bool shortcutOpened(const Sample &sample, double now_s) const;
    // 仅在执行轨完整通过后持有，切换时清空，控制线程独占。
    std::shared_ptr<const MapView> proof_map_;
    std::optional<double> inside_s_;
    double next_s_ = 0;
    double previous_s_ = 0;
    bool paused_ = false;
    bool discard_job_ = false;
    bool moving_job_ = false;
    bool urgent_job_ = false;
    bool refresh_ = false;

    /** @brief 由远及近寻找经最新地图和运动学验证的未来停车分支。
     * @param now_s 当前 ROS 秒，必须存在主轨和风险预报。
     * @return 最晚采样可用的停车分支，无法验证则为空。
     */
    Plan reserve(double now_s) const;
    /** @brief 检查旧轨安全前缀，优先保留已复核的正常接续。
     * @param now_s 当前 ROS 秒。
     */
    void protect(double now_s);
    /** @brief 在同一绝对时刻核对父轨和新轨的 PVAJ 并原子接管。
     * @param candidate 已在最新地图复核的正常轨迹或制动分支，共享只读。
     * @return 接续或静止起飞成功时为真。
     */
    bool commit(Plan candidate);
    /** @brief 已无通过复核的安全延续时锁定故障，禁止用静止重启掩盖中断。 */
    void emergency();

    /** @brief 使旧目标的后台作业和待切换计划失效，保留仍可停车的已提交段。 */
    void invalidate();
    /** @brief 中止失去证据的参考流，仿真器在最后的采样位置锁定。 */
    void revoke();
    /** @brief 发起一次非阻塞规划，终点始终使用用户的真实目标。
     * @param now_s 当前 ROS 秒，切换点由前瞻时长决定。
     * @param refine_final 是否仅对仍然安全的终段尝试缩短路程。
     */
    void start(double now_s, bool refine_final);
    /** @brief 正在安全制动时只允许有额外净空和可用备份的主轨提前接手。
     * @param candidate 已通过主轨复核的候选，非空且仅在控制线程借用。
     * @param now_s 当前 ROS 秒。
     * @return 常规接续或制动退出证据充分时为真，已出现风险则交给紧急调度。
     */
    bool canResume(const Plan &candidate, double now_s) const;
    /** @brief 回收异步解，拒绝过期父轨、目标、切换点或地图失效的结果。
     * @param now_s 当前 ROS 秒。
     */
    void collect(double now_s);
    /** @brief 在最新地图检查剩余轨迹，并按绝对切换点原子替换。
     * @param now_s 当前 ROS 秒。
     * @param updated 是否收到新版本。
     */
    void advance(double now_s, bool updated);
    /** @brief 按实测位姿及速度执行到达判定，调度必要的局部重规划。
     * @param now_s 当前 ROS 秒。
     * @param updated 本周期是否取得新地图。
     */
    void dispatch(double now_s, bool updated);

public:
    /** @brief 建立静态场景的单目标导航会话。
     * @param settings 已验证的独立参数副本，不合法时抛异常。
     */
    explicit Navigation(Settings settings);
    /** @brief 独立缓存最新世界系实测位置，监督线程串行调用。
     * @param stamp_s 里程计采样 ROS 秒，丢弃乱序和非有限值。
     * @param position_m 世界系米制位置，只借用至返回。
     */
    void observe(double stamp_s, const Position &position_m);

    /** @brief 设置或替换导航目标。已到达后同点可重发，故障锁定期间拒绝新任务。
     * @param goal_m 世界系目标，米，必须有限。
     */
    void setGoal(const Position &goal_m);
    /** @brief 显式复位锁定故障，要求故障后新鲜静止反馈和机体净空，原任务作废。
     * @param sample 当前只读快照，空指针或速度缺失拒绝复位。
     * @param now_s 当前 ROS 秒，控制线程串行调用。
     * @return 已回到等待新目标状态为真，否则保持锁定。
     */
    bool resetFault(const Sample &sample, double now_s);
    /** @brief 取消目标，沿仍有效的局部停车段退出。 */
    void cancel();
    /** @brief 暂停时保留目标、禁止接续，恢复后可从运动中重新接续。
     * @param paused 是否暂停。
     */
    void pause(bool paused);
    /** @brief 控制时钟推进，调用者已在墙钟超时时清空输入。
     * @param sample 同戳传感器和地图快照，共享只读所有权，缺失时为空。
     * @param now_s ROS 绝对秒，不允许时钟回退。
     * @return 可执行的世界系 PVAJ，无授权时为空，异常锁定 Fault。
     */
    std::optional<State> tick(Sample sample, double now_s);
    /** @brief 读取当前状态。
     * @return 同一线程借用到下一次状态改变。
     */
    const Status &status() const { return status_; }
};

}  // namespace motion_planner::navigation
