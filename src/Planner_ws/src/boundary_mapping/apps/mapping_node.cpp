#include <boundary_mapping/mapping_runtime.hpp>
#include <ros/ros.h>

/** @brief 启动独立建图，单线程依次处理配对扫描与历史写入。
 * @param argc ROS 命令行参数数量。
 * @param argv 系统持有的非空参数列表，仅在启动期间借用。
 * @return 正常退出为零，配置、融合或存储异常时返回非零。
 */
int main(int argc, char **argv) {
    ros::init(argc, argv, "boundary_mapping");
    try {
        mapping::MappingRuntime runtime;
        ros::spin();
    } catch (const std::exception &error) {
        ROS_FATAL("%s", error.what());
        return 1;
    }
    return 0;
}
