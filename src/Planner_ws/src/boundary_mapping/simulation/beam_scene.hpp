#pragma once
#include <livox_ros_driver2/BeamFrame.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <Eigen/Geometry>
#include <vector>
#include <optional>
#include <algorithm>

namespace beam_scene {
using Vec = Eigen::Vector3d;
using Frame = livox_ros_driver2::BeamFrame;
// 森林配置中真实回波限于 12 m，MARSIM 未命中标记在两倍量程。
constexpr double horizon_m = 12.;
constexpr double plane_x_m = -1.875;
constexpr double altitude_m = 1.125;
// 将森林上空的 MARSIM 采样平移到局部测试系，沿用标准稠密审计范围。
constexpr double renderer_height_offset_m = 24.;
constexpr double board_bottom_m = 1.;
constexpr double prior_offset_m = 2.5;
constexpr double grid_m = 0.25;
constexpr unsigned prior_frames = 4;
constexpr unsigned panel_frames = 6;
constexpr unsigned dwell_frames = 20;
constexpr unsigned dropout_start = prior_frames + panel_frames;
constexpr unsigned reveal_start = dropout_start + 3 * dwell_frames;
constexpr unsigned end_frame = reveal_start + 10;

/** @brief 构造离散实验视点，忽略转场时间，不下发飞控指令。
 * @param index 从零开始的采样序号。
 * @return 世界系米制位姿，先生成有界自由先验，再在三处重复观测。
 */
inline nav_msgs::Odometry pose(unsigned index) {
    nav_msgs::Odometry odom;
    odom.header.frame_id = "world";
    odom.header.stamp = ros::Time::now();
    odom.child_frame_id = "forest_body";
    odom.pose.pose.orientation.w = 1;
    auto &position = odom.pose.pose.position;
    constexpr double lateral_m = 1.5;
    position.z = index < prior_frames ? altitude_m + prior_offset_m : altitude_m;
    if (index >= dropout_start + dwell_frames && index < dropout_start + 2 * dwell_frames) {
        position.y = lateral_m;
    }
    if (index >= dropout_start + 2 * dwell_frames && index < reveal_start) {
        position.y = -lateral_m;
    }
    return odom;
}

/** @brief 给实际渲染方向插入测试板遮挡及回波失效，不允许背景穿透。
 * @param index 本次实验序号。
 * @param origin 仿真世界系雷达原点（米）。
 * @param unit 实际 MARSIM 输出方向。
 * @param depth_m 有效测距或无回波。
 * @return 注入故障后的首次测距（米），空值保留方向但无 XYZ 端点。
 */
inline std::optional<double> panel(unsigned index, const Vec &origin, const Vec &unit,
                                   std::optional<double> depth_m) {
    // 已建板在 -X 方向。失效后其后方也没有有效测距。
    if (unit.x() < 0) {
        const double distance = plane_x_m / unit.x();
        const Vec hit = origin + distance * unit;
        if (std::abs(hit.y()) <= 0.75 && hit.z() >= board_bottom_m && hit.z() < board_bottom_m + 1 &&
            (!depth_m || distance < *depth_m)) {
            if (index >= dropout_start) {
                return std::nullopt;
            }
            return distance;
        }
    }

    // 末段在 +X 侧出现可测量背景，检查休眠目标能否重新提供信息。
    if (index >= reveal_start && unit.x() > 0) {
        constexpr double background_x_m = 4.375;
        const double distance = background_x_m / unit.x();
        const Vec hit = origin + distance * unit;
        if (std::abs(hit.y()) <= 2 && hit.z() >= board_bottom_m && hit.z() < board_bottom_m + 2 &&
            (!depth_m || distance < *depth_m)) {
            return distance;
        }
    }
    return depth_m;
}

/** @brief 把渲染方向转为雷达系百分之一度，距离无效时只输出方向。
 * @param[in,out] frame 同时刻原始观测缓冲。
 * @param unit 雷达系单位方向。
 * @param range_m 有效回波距离（米）或无测距。
 */
inline void append(Frame &frame, const Vec &unit, std::optional<double> range_m) {
    constexpr double cdeg_per_rad = 18000. / M_PI;
    constexpr int turn = 36000;
    constexpr double mm_per_m = 1000;
    livox_ros_driver2::RawBeam sample;
    const int azimuth = std::lround(std::atan2(unit.y(), unit.x()) * cdeg_per_rad);
    sample.phi_cdeg = (azimuth + turn) % turn;
    sample.theta_cdeg = std::lround(std::acos(std::clamp(unit.z(), -1., 1.)) * cdeg_per_rad);
    if (range_m) {
        sample.depth_mm = std::lround(*range_m * mm_per_m);
    }
    frame.beams.push_back(sample);
}

/** @brief 模拟一次俯视已知地板的先验扫描，真值只以有效回波送入 Mapper。
 * @param origin_m 雷达世界位置（米）。
 * @param[in,out] frame 同时刻原始方向。
 * @param[out] echoes 世界系地板测量（米），仅在实验初始化使用。
 */
inline void seed(const Vec &origin_m, Frame &frame, std::vector<Vec> &echoes) {
    constexpr int half_cells = 13;
    constexpr double spacing_m = grid_m / 2;
    constexpr double floor_m = altitude_m - grid_m;
    for (int x = -2 * half_cells; x < 2 * half_cells; ++x) {
        for (int y = -2 * half_cells; y < 2 * half_cells; ++y) {
            const Vec hit((x + 0.5) * spacing_m, (y + 0.5) * spacing_m, floor_m);
            const Vec delta = hit - origin_m;
            append(frame, delta.normalized(), delta.norm());
            echoes.push_back(hit);
        }
    }
}
} // namespace beam_scene
