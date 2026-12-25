#include "config/ros_options.hpp"
#include "io/ros1/planner_io.hpp"
#include <boundary_mapping/mapping_runtime.hpp>
#include <ros/callback_queue.h>

/** @brief 启动单写地图、独立监督队列及按需启动的预览工作线程。
 * @param argc ROS 命令行参数数量。
 * @param argv 系统持有的非空命令行参数，仅启动时借用。
 * @return 正常退出为零，配置、地图或输入流一致性异常时停止并返回非零。
 */
int main(int argc, char **argv) {
    ros::init(argc, argv, "planner_node");
    try {
        // 先校验规划配置，独立队列避免地图遍历阻塞任务撤销和超时处理。
        ros::CallbackQueue task_queue;
        ros::NodeHandle planner("planner");
        planner.setCallbackQueue(&task_queue);
        const auto options = motion_planner::readOptions(planner);
        const auto period_s = motion_planner::readPeriod(planner, options);
        motion_planner::Supervisor supervisor(options, motion_planner::readPreviewTask(planner));
        motion_planner::PlannerIO tasks(planner, supervisor, period_s, motion_planner::readSimulationGoals(planner));

        // 主队列独占 Mapper，只有冻结后的值交给任务监督器。
        mapping::MappingRuntime mapping([&supervisor](mapping::planning::MapSample sample) {
            if (!supervisor.accept(std::move(sample), motion_planner::Clock::now())) {
                throw std::runtime_error("map stream identity or revision changed");
            }
        });

        // 按逆序先停止任务回调，再释放地图与监督器的在途工作。
        constexpr int single_writer = 1;
        ros::AsyncSpinner spinner(single_writer, &task_queue);
        spinner.start();
        ros::spin();
    } catch (const std::exception &error) {
        ROS_FATAL("%s", error.what());
        return 1;
    }
    return 0;
}
