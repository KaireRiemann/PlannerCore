#pragma once

#include "planning/flight.hpp"
#include <future>

namespace motion_planner::navigation {

enum class Phase { WaitInput, WaitGoal, Planning, Executing, Stopping, Paused, Recovery, Settling, Arrived, Fault };

struct Status {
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

    /** @brief 校验任务诊断及累计切换次数。
     * @return 计数非负、耗时与接续误差有限时为真。
     */
    bool isValid() const {
        return brakes >= 0 && rejected >= 0 && joins >= 0 && searches >= 0 && revoked >= 0 &&
               std::isfinite(join_error) && std::isfinite(plan_ms) && plan_ms >= 0.0;
    }
};

/** 单执行线程独占，建图只传入不可变快照，后台作业不捕获本对象。 */
class Navigation {
    Settings settings_;
    Status status_;
    std::future<Result> job_;
    Sample last_;
    std::optional<double> inside_s_;
    double next_s_ = 0;
    double previous_s_ = 0;
    bool paused_ = false;
    bool discard_job_ = false;

    /** @brief 使旧目标的后台作业和待切换计划失效，保留仍可停车的已提交段。 */
    void invalidate();
    /** @brief 中止失去证据的参考流，仿真器在最后的采样位置锁定。 */
    void revoke();
    /** @brief 发起一次非阻塞规划，终点始终使用用户的真实目标。
     * @param now_s 当前 ROS 秒，切换点由前瞻时长决定。
     */
    void start(double now_s);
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
     */
    void dispatch(double now_s);

public:
    /** @brief 建立静态场景的单目标导航会话。
     * @param settings 已验证的独立参数副本，不合法时抛异常。
     */
    explicit Navigation(Settings settings);
    /** @brief 设置或替换长期导航目标。
     * @param goal_m 世界系目标，米，必须有限。
     */
    void setGoal(const Position &goal_m);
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
