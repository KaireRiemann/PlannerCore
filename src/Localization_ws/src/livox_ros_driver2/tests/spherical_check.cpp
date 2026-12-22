#include "io/beam_frame.h"
#include <stdexcept>
using namespace livox_ros;
/** @brief 用同批正交回波和零距离检查定位、旁路、丢包与损坏包隔离。
 * @return 全部通过返回零，失配抛出异常。
 */
int main() {
    RawPacket packet{};
    packet.time_stamp = kNsPerSecond;
    packet.point_interval = 5000;
    packet.line_num = kLineNumberMid360;
    packet.clock_synced = true;
    packet.point_num = 2;
    packet.raw_data.resize(2 * sizeof(LivoxLidarSpherPoint));
    const LivoxLidarSpherPoint echo{2000, 9000, 9000, 20, 1};
    const LivoxLidarSpherPoint empty{0, 8700, 12500, 0, 0};
    std::memcpy(packet.raw_data.data(), &echo, sizeof(echo));
    std::memcpy(packet.raw_data.data() + sizeof(echo), &empty, sizeof(empty));

    // 非零平移不应制造近场假回波。
    const ExtParameterDetailed transform{{100, 0, 0}, {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
    const auto hit = localizationPoint(packet, 0, transform);
    const auto miss = localizationPoint(packet, 1, transform);
    if (std::abs(hit.x - 0.1f) > 1e-6 || hit.y != 2 || std::abs(hit.z) > 1e-6 || miss.y || miss.x ||
        miss.z || miss.line != 1 || miss.offset_time != packet.time_stamp + packet.point_interval) {
        throw std::runtime_error("Localization mismatch");
    }

    // 真实队列转移所有权，丢包不能生成无回波样本。
    BeamQueue queue;
    auto copy = packet;
    queue.append(std::move(copy));
    packet.udp_count = 2;
    packet.time_stamp += 2 * packet.point_interval;
    queue.append(std::move(packet));
    queue.finish();
    const auto batch = queue.take();
    if (!batch || queue.take()) {
        throw std::runtime_error("Queue mismatch");
    }
    const auto frame = makeBeamFrame(*batch, "lidar");
    if (!frame || frame->beams.size() != 4 || frame->packet_gaps != 1 || frame->beams.back().depth_mm ||
        frame->beams.back().phi_cdeg != empty.phi || frame->beams.back().offset_time_ns != 15000) {
        throw std::runtime_error("Beam mismatch");
    }
    auto malformed = *batch;
    malformed.packets.front().raw_data.clear();
    if (makeBeamFrame(malformed, "lidar")) {
        throw std::runtime_error("Truncated packet");
    }
    return 0;
}
