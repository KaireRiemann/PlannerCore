#include "io/beam_frame.h"
#include "comm/pub_handler.h"
#include <stdexcept>
using namespace livox_ros;
namespace {
/** @brief 通过驱动实际分派与偏移处理获取定位输入，未设置驱动外参时应为恒等变换。
 * @param packet 抓取或构造的单设备原始包副本，时间为纳秒。
 * @return 按包内顺序排列的米制定位点，时间已扣除包基准。
 */
std::vector<PointXyzlt> decode(RawPacket packet) {
    LidarPubHandler handler;
    handler.PointCloudProcess(packet);
    if (handler.GetLidarBaseTime() != packet.time_stamp) {
        throw std::runtime_error("Base timestamp mismatch");
    }
    handler.SetLidarOffsetTime(packet.time_stamp);
    std::vector<PointXyzlt> points;
    handler.GetLidarPointClouds(points);
    return points;
}

/** @brief 对照笛卡尔与球坐标的垂直回波、零距离和元数据，不启动硬件采集。 */
void checkDriver() {
    RawPacket packet{};
    packet.lidar_type = LidarProtoType::kLivoxLidarType;
    packet.time_stamp = kNsPerSecond;
    packet.line_num = kLineNumberMid360;
    packet.point_interval = 5000;
    packet.point_num = 2;

    // 垂直射线在没有设备外参时不能引入水平运动。
    const LivoxLidarCartesianHighRawPoint xyz{0, 0, 2000, 35, 1};
    packet.data_type = kLivoxLidarCartesianCoordinateHighData;
    packet.raw_data.assign(packet.point_num * sizeof(xyz), 0);
    std::memcpy(packet.raw_data.data(), &xyz, sizeof(xyz));
    const auto reference = decode(packet);

    const LivoxLidarSpherPoint spherical{2000, 0, 0, 35, 1};
    packet.data_type = kLivoxLidarSphericalCoordinateData;
    packet.raw_data.assign(packet.point_num * sizeof(spherical), 0);
    std::memcpy(packet.raw_data.data(), &spherical, sizeof(spherical));
    const auto converted = decode(packet);

    // 第二个零槽仍保留原始时间和线号，避免后续样本错位。
    if (reference.size() != packet.point_num || converted.size() != packet.point_num ||
        reference.front().y != 0 || reference.front().z != 2) {
        throw std::runtime_error("Invalid default extrinsic or point count");
    }
    for (size_t index = 0; index < converted.size(); ++index) {
        const auto &expected = reference[index];
        const auto &actual = converted[index];
        if (actual.x != expected.x || actual.y != expected.y || actual.z != expected.z ||
            actual.offset_time != expected.offset_time || actual.line != expected.line ||
            actual.intensity != expected.intensity || actual.tag != expected.tag) {
            throw std::runtime_error("Cartesian and spherical dispatch disagree");
        }
    }
}
} // namespace

/** @brief 用同批正交回波和零距离检查定位、旁路、丢包与损坏包隔离。
 * @return 全部通过返回零，失配抛出异常。
 */
int main() {
    checkDriver();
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
