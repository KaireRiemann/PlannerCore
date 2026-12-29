#include "config/navigation.hpp"
#include "io/ros1/navigation_io.hpp"
#include <boundary_mapping/mapping_runtime.hpp>
#include <ros/callback_queue.h>

/** @brief 运行单写建图和独立控制队列，只向仿真器发参考。
 * @param argc 参数数目。
 * @param argv 进程持有的非空启动参数，仅读取。
 * @return 正常退出为零，配置或地图流异常返回非零。
 */
int main(int argc, char **argv) {
    ros::init(argc, argv, "navigation_node");
    try {
        ros::CallbackQueue control;
        ros::NodeHandle node("planner");
        node.setCallbackQueue(&control);
        motion_planner::navigation::Interface navigation(node, motion_planner::navigation::readSettings(node));
        mapping::MappingRuntime mapping([&navigation](mapping::planning::MapSample sample) {
            navigation.update(std::move(sample));
        });

        // 主线程独占地图，退出时先停执行队列再释放不可变快照。
        ros::AsyncSpinner spinner(1, &control);
        ros::AsyncSpinner commands(1, &navigation.commands());
        commands.start();
        spinner.start();
        ros::spin();
    } catch (const std::exception &error) {
        ROS_FATAL("%s", error.what());
        return 1;
    }
    return 0;
}
