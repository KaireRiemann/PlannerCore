#pragma once
#include "model/planning_context.hpp"
#include <future>
#include <mutex>

namespace motion_planner {

/** 单写任务监督器。仅接收地图的方法可与其余方法并发。 */
class Supervisor {
public:
    /** @brief 固定本次运行的时间预算与几何模型。
     * @param options 已校验的配置，非法时抛出参数异常。
     * @param task 计算静态预览的独立策略，空时使用直线和余量盒检查。
     */
    explicit Supervisor(Options options, PreviewTask task = {});

    /** @brief 从建图线程交付完整帧，保留最新版本，拒绝旧帧和坐标身份变化。
     * @param sample 新融合的地图与同戳机体位姿，转移副本所有权。
     * @param received 单调接收时间，仅用于看门狗。
     * @return 成功更新返回真，输入无效、版本未前进或地图身份不符时为假。
     */
    bool accept(MapSample sample, Clock::time_point received);

    /** @brief 接收新目标并使旧作业失效，不能越过暂停。
     * @param goal_m 地图世界系目标（m）。
     * @param frame_id 目标坐标系，必须与当前地图相同。
     * @return 接受时为真，尚无地图、参考系不符、故障或非有限时保留原任务并返回假。
     */
    bool setGoal(const Position &goal_m, const std::string &frame_id);

    /** @brief 撤销任务，迟到的旧结果不得重新激活预览。 */
    void cancel();

    /** @brief 暂停或恢复任务，恢复时以最新版本重算。
     * @param paused 请求暂停时为真，否则为恢复。
     */
    void setPaused(bool paused);

    /** @brief 非阻塞推进监督状态。每次仅有一个异步作业，在新扫描上重新检查。
     * @param now_ns 当前 ROS 时刻（ns），过期输入或未来帧不允许展示。
     * @param now 本机单调时刻，防止仿真时钟冻结时无限沿用旧结果。
     * @return 当前版本的完整报告。后台异常锁存 Fault，不产生控制命令。
     */
    Report tick(std::uint64_t now_ns, Clock::time_point now);

private:
    /** @brief 持锁清除预览结论和同一版本的轨迹，不改变在途作业的所有权。 */
    void invalidate();

    /** @brief 回收已完成的后台任务，不等待仍在处理的作业。
     * @details 仅在任务世代和只读快照均匹配时采用结果。调用者持有互斥锁。
     */
    void collect();

    /** @brief 在同一临界区检查两个时钟与当前输入是否相容。
     * @param now_ns ROS 时间（ns）。
     * @param now 单调时钟当前值。
     * @return 两时钟的年龄均在允许范围内时为真。
     */
    bool fresh(std::uint64_t now_ns, Clock::time_point now) const;

    Options options_;
    PreviewTask task_;
    std::shared_ptr<const PreviewPath> trajectory_;
    std::mutex mutex_;
    std::shared_ptr<const MapSample> sample_;
    Clock::time_point received_{};
    std::optional<Position> goal_m_;
    std::uint64_t generation_ = 0;
    bool paused_ = false;
    bool fault_ = false;
    std::optional<Phase> result_;
    std::optional<PlanningContext> running_;
    std::future<PreviewDecision> job_;
};

} // namespace motion_planner
