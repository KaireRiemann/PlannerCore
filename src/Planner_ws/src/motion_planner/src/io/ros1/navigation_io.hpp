#pragma once

#include "runtime/navigation.hpp"
#include <ros/ros.h>
#include <ros/callback_queue.h>
#include <mutex>
#include <geometry_msgs/PoseStamped.h>
#include <std_srvs/SetBool.h>
#include <std_srvs/Trigger.h>

namespace motion_planner::navigation {

/** 地图、监督和指令采样分别在不同队列，指令队列只读取已提交的不可变曲线。 */
class Interface {
    const Settings settings_;
    Navigation controller_;
    std::mutex mutex_;
    Sample latest_;
    Clock::time_point received_;
    ros::Subscriber click_, goal_;
    ros::ServiceServer cancel_, pause_, reset_;
    std::optional<Phase> logged_phase_;
    int logged_brakes_ = 0;
    int logged_revoked_ = 0;
    bool logged_hazard_ = false;
    double next_report_s_ = 0.0;

    /** @brief 控制线程输出状态迁移、故障原因和低频飞行摘要。
     * @param sample 本周期只读地图与反馈，可空。
     * @param now_s 控制采样时刻（ROS 秒）。
     */
    void report(const Sample &sample, double now_s);

    /** @brief 静止且有新地图时允许操作员显式清除故障。
     * @param request ROS 空请求，调用期间借用。
     * @param[out] response 是否已恢复等待新目标。
     * @return 服务已响应，执行结果以响应字段为准。
     */
    bool reset(std_srvs::Trigger::Request &request, std_srvs::Trigger::Response &response);
    ros::Publisher command_, status_, scene_;
    ros::Subscriber feedback_;
    std::mutex execution_mutex_;
    Plan active_;
    Plan brake_;
    std::optional<State> terminal_;
    double valid_until_s_ = 0;
    double authorized_s_ = 0;
    Clock::time_point lease_;
    ros::CallbackQueue commands_;
    ros::WallTimer sampler_;

    /** @brief 专用队列采样已授权的主轨或到期停车分支，不等待规划、地图和绘图。
     * @param event 墙钟触发事件，曲线相位使用当前绝对 ROS 秒。
     */
    void publishReference(const ros::WallTimerEvent &event);
    ros::WallTimer timer_;
    ros::Publisher cycles_;
    ros::Publisher channels_;
    ros::Publisher corridors_;

    /** @brief 发布单次作业结果及安全复核耗时，独立于低频界面刷新。
     * @param stamp 本次轨迹采样时刻，ROS 时间。
     * @param sample 本周期冻结地图，可空，仅调用期间借用。
     * @param controller_ms 本次控制决策墙钟毫秒，含最新地图复核，不含 ROS 发布。
     */
    void publishCycle(ros::Time stamp, const Sample &sample, double controller_ms);
    Path trail_;
    double next_display_s_ = 0;

    /** @brief 接收世界系目标，二维点击使用配置的高度。
     * @param message 仅回调期间借用的目标，米。
     * @param planar 是否来自 RViz 二维导航工具。
     */
    void acceptGoal(const geometry_msgs::PoseStamped &message, bool planar);
    /** @brief 撤销导航任务，沿当前停车段结束。
     * @param request 空请求。
     * @param[out] response 返回已接受撤销的结果。
     * @return 服务处理成功时为真。
     */
    bool cancel(std_srvs::Trigger::Request &request, std_srvs::Trigger::Response &response);
    /** @brief 暂停或继续导航。
     * @param request true 暂停。
     * @param[out] response 记录处理结果。
     * @return 服务处理成功时为真。
     */
    bool pause(std_srvs::SetBool::Request &request, std_srvs::SetBool::Response &response);
    /** @brief 推进监督时钟并更新命令线程的时间授权。
     * @param event 单调调度事件，状态采样仍使用 ROS 时间。
     */
    void tick(const ros::WallTimerEvent &event);
    /** @brief 降频发布状态及已执行航迹。
     * @param stamp 当前 ROS 时间。
     * @param sample 可以为空的只读快照。
     */
    void display(ros::Time stamp, const Sample &sample);

public:
    /** @brief 建立仿真专用命令与诊断通道。
     * @param node 已绑定单线程队列的节点。
     * @param settings 世界系导航参数副本。
     */
    Interface(ros::NodeHandle &node, Settings settings);

    /** @brief 获取由应用入口管理生命周期的命令队列。
     * @return 仅借用至本对象析构，入口必须先停队列。
     */
    ros::CallbackQueue &commands() {
        return commands_;
    }
    /** @brief 原子交付最新不可变地图，要求同一地图、世界系与时间递增。
     * @param sample 由建图线程移动交付的地图和同步位姿，非法流抛异常。
     */
    void update(mapping::planning::MapSample sample);
};

}  // namespace motion_planner::navigation
