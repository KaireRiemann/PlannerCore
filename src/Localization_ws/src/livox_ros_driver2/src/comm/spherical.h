#pragma once
#include "comm/comm.h"
#include "livox_lidar_def.h"
#include <cmath>
#include <cstring>

namespace livox_ros {
/** @brief 校验球坐标包，避免越界读取和通道编号除零。
 * @param packet SDK 原始小端包，只读借用。
 * @return 仅在包体长度与声明的非空样本数一致时接受。
 */
inline bool validSpherical(const RawPacket &packet) {
    return packet.point_num > 0 && packet.point_num <= kMaxPointPerEthPacket && packet.line_num > 0 &&
           packet.raw_data.size() == packet.point_num * sizeof(LivoxLidarSpherPoint);
}

/** @brief 读取已验证包的球坐标，避免未对齐结构体引用。
 * @param packet 通过 validSpherical 的小端包。
 * @param index 小于 point_num 的包内序号。
 * @return 毫米、百分之一度编码的测量副本。
 */
inline LivoxLidarSpherPoint sphericalAt(const RawPacket &packet, uint32_t index) {
    LivoxLidarSpherPoint sample{};
    std::memcpy(&sample, packet.raw_data.data() + index * sizeof(sample), sizeof(sample));
    return sample;
}

/** @brief 将球坐标还原成定位约定的米制 XYZ，保持无效槽及逐点时序。
 * @param packet 已验证包，沿用现有定位通道的采样间隔（ns）。
 * @param index 合法包内序号。
 * @param transform 与笛卡尔分支相同的驱动外参，平移单位 mm。
 * @return 定位点副本，零测距始终保持零向量，不受平移影响。
 */
inline PointXyzlt localizationPoint(const RawPacket &packet, uint32_t index,
                                    const ExtParameterDetailed &transform) {
    const auto raw = sphericalAt(packet, index);
    PointXyzlt output{};
    output.intensity = raw.reflectivity;
    output.tag = raw.tag;
    output.line = index % packet.line_num;
    output.offset_time = packet.time_stamp + index * packet.point_interval;
    constexpr uint16_t half_turn = 18000;
    if (!raw.depth || raw.theta > half_turn || raw.phi > 2 * half_turn) {
        return output;
    }

    // 先还原雷达系坐标，驱动外参只施加一次。
    const double rad_per_cdeg = PI / half_turn;
    constexpr double mm_per_m = 1000.;
    const double theta = raw.theta * rad_per_cdeg;
    const double phi = raw.phi * rad_per_cdeg;
    const double horizontal_mm = raw.depth * std::sin(theta);
    const double x_mm = horizontal_mm * std::cos(phi);
    const double y_mm = horizontal_mm * std::sin(phi);
    const double z_mm = raw.depth * std::cos(theta);
    constexpr int X = 0, Y = 1, Z = 2;
    auto component = [&](int axis, double source_mm) {
        if (packet.extrinsic_enable) {
            return source_mm / mm_per_m;
        }
        const auto &row = transform.rotation[axis];
        return (row[X] * x_mm + row[Y] * y_mm + row[Z] * z_mm + transform.trans[axis]) / mm_per_m;
    };
    output.x = component(X, x_mm);
    output.y = component(Y, y_mm);
    output.z = component(Z, z_mm);
    return output;
}
} // namespace livox_ros
