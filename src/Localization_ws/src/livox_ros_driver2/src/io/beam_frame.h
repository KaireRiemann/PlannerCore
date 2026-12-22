#pragma once
#include "comm/spherical.h"
#include "comm/beam_queue.h"
#include <livox_ros_driver2/BeamFrame.h>
#include <limits>

namespace livox_ros {
/** @brief 在驱动主线程组装单雷达旁路观测，所有时间沿用定位包的纳秒时基。
 * @param batch 同一次定位发布的球坐标包，只读借用。
 * @param frame_id 原始雷达坐标系名，安装外参由接收端处理。
 * @return 独立 ROS 消息，混合设备、时间异常或损坏的批次返回空。
 */
inline livox_ros_driver2::BeamFramePtr makeBeamFrame(const BeamQueue::Batch &batch,
                                                     const std::string &frame_id) {
    if (batch.packets.empty()) {
        return {};
    }
    const auto &first = batch.packets.front();
    if (first.time_stamp >= kRosTimeMax) {
        return {};
    }
    livox_ros_driver2::BeamFramePtr frame(new livox_ros_driver2::BeamFrame);
    frame->header.frame_id = frame_id;
    frame->header.stamp.fromNSec(first.time_stamp);
    frame->sequence = batch.sequence;
    frame->sensor_id = first.handle;
    frame->clock_synced = true;
    frame->beams.reserve(batch.packets.size() * first.point_num);
    uint16_t expected = first.udp_count;
    uint64_t previous_ns = first.time_stamp;

    // 设备帧的包计数允许归零。未同步的主机接收时间仅供诊断。
    for (const auto &packet : batch.packets) {
        if (!validSpherical(packet) || packet.handle != first.handle ||
            packet.time_stamp < previous_ns) {
            return {};
        }
        if (packet.udp_count != expected && packet.udp_count != 0) {
            ++frame->packet_gaps;
        }
        expected = packet.udp_count + 1;
        previous_ns = packet.time_stamp;
        ++frame->packet_count;
        frame->clock_synced = frame->clock_synced && packet.clock_synced;

        // 和定位分支保留相同的包内索引，零距离的角度不能丢失。
        for (uint32_t index = 0; index < packet.point_num; ++index) {
            const uint64_t offset_ns =
                packet.time_stamp - first.time_stamp + index * packet.point_interval;
            if (offset_ns > std::numeric_limits<uint32_t>::max()) {
                return {};
            }
            const auto raw = sphericalAt(packet, index);
            livox_ros_driver2::RawBeam beam;
            beam.offset_time_ns = offset_ns;
            beam.depth_mm = raw.depth;
            beam.theta_cdeg = raw.theta;
            beam.phi_cdeg = raw.phi;
            beam.reflectivity = raw.reflectivity;
            beam.tag = raw.tag;
            beam.line = index % packet.line_num;
            frame->beams.push_back(beam);
        }
    }
    return frame;
}
} // namespace livox_ros
