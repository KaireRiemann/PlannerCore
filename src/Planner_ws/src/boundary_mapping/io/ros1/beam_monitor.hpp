#pragma once
#include "cloud_callback.hpp"
#include <ros/ros.h>

namespace mapping {
// 单写者提交不可变历史快照，工作线程只持有副本，无法对 Mapper 投票。
class BeamMonitor {
  public:
    /** @brief 读取 ROS 私有参数并启动有界队列，非法配置拒绝启动。
     * @param priv 节点私有句柄。
     * @param config 当前地图参数。
     * @param translation_m 雷达相对机体的平移（米）。
     */
    BeamMonitor(ros::NodeHandle &priv, const Config &config, Point translation_m);
    /** @brief 取消订阅并等待旁路线程退出，须在 ROS 主线程销毁。 */
    ~BeamMonitor();
    /** @brief 在单写线程提交同一时间的只读地图摘要，队列满时丢弃。
     * @param map 已完成本帧融合的地图，只在调用期间借用。
     * @param odom 与点云同时间戳的世界系机体位姿。
     */
    void submit(const Mapper &map, const Odom &odom);

  private:
    struct Worker;
    std::unique_ptr<Worker> worker_;
};
} // namespace mapping
