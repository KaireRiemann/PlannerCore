#include "view_codec.hpp"
#include <algorithm>
#include <cstring>
#include <limits>

namespace history {
namespace {
constexpr unsigned version = 1;
constexpr unsigned byte_bits = 8;
constexpr unsigned mask_bits = 4;
constexpr unsigned mask_limit = (1u << mask_bits) - 1;
constexpr unsigned sleep_bit = 1u << 7;
constexpr unsigned face_limit = N * N * N * face_directions;
constexpr unsigned id_bytes = sizeof(FaceId);
constexpr unsigned count_bytes = 4;
constexpr unsigned axes = 3;
constexpr unsigned pose_bytes = axes * sizeof(double);
constexpr unsigned reference_bits = 7;
constexpr unsigned continuation = 1u << reference_bits;
constexpr unsigned reference_bytes = 4;
constexpr int Z = 2;
using Position = std::array<double, axes>;
static_assert(std::numeric_limits<double>::is_iec559 && sizeof(double) == sizeof(uint64_t));
static_assert(face_limit <= std::numeric_limits<FaceId>::max());

/** @brief 追加指定宽度的低位字节，消除宿主字节序依赖。
 * @param[in,out] data 本块输出缓冲。
 * @param value 无符号数值或双精度坐标位模式。
 * @param length_bytes 写入宽度，至多八字节。
 */
void append(Bytes &data, uint64_t value, unsigned length_bytes) {
    for (unsigned offset = 0; offset < length_bytes; ++offset) {
        data.push_back(static_cast<uint8_t>(value));
        value >>= byte_bits;
    }
}

/** @brief 字典编号与子面掩码合并编码，常用的前八个视点每次引用只需一字节。
 * @param[in,out] data 输出缓冲。
 * @param view_index 块内视点编号。
 * @param mask 四位非空覆盖码。
 */
void reference(Bytes &data, unsigned view_index, unsigned mask) {
    unsigned value = (view_index << mask_bits) | mask;
    while (value >= continuation) {
        data.push_back(static_cast<uint8_t>(value | continuation));
        value >>= reference_bits;
    }
    data.push_back(static_cast<uint8_t>(value));
}

struct Reader {
    const Bytes &data;
    size_t offset = 0;
    /** @brief 检查剩余长度再读取小端数值。
     * @param length_bytes 请求宽度，至多八字节。
     * @return 无符号位模式，截断时抛异常。
     */
    uint64_t read(unsigned length_bytes) {
        if (length_bytes > data.size() - offset) {
            throw std::runtime_error("truncated frontier page");
        }
        uint64_t result = 0;
        for (unsigned index = 0; index < length_bytes; ++index) {
            result |= uint64_t(data[offset++]) << (byte_bits * index);
        }
        return result;
    }
    /** @brief 解码有限长度的变长引用，拒绝越界索引。
     * @param origins 当前块的世界系米制视点表。
     * @return 对应视点与子面覆盖，损坏则抛异常。
     */
    View view(const std::vector<Eigen::Vector3d> &origins) {
        unsigned value = 0;
        for (unsigned part = 0; part < reference_bytes; ++part) {
            const unsigned byte = read(1);
            value |= (byte & (continuation - 1)) << (part * reference_bits);
            if (byte < continuation) {
                return {origins.at(value >> mask_bits), value & mask_limit};
            }
        }
        throw std::runtime_error("invalid frontier reference");
    }
};
} // namespace

bool Track::isValid() const {
    if (views.empty() || views.size() > view_slots || (dormant && views.size() < 2)) {
        return false;
    }
    for (const auto &view : views) {
        if (!view.origin_m.allFinite() || !view.mask || view.mask > mask_limit) {
            return false;
        }
    }
    return true;
}

FaceId faceId(Index cell, int direction) {
    if (direction < 0 || unsigned(direction) >= face_directions) {
        throw std::invalid_argument("invalid frontier direction");
    }
    return (col(cell) * N + local(cell[Z])) * face_directions + direction;
}

Bytes packViews(const ViewPage &page) {
    // 按首次出现分配编号，避免重复存储同一帧覆盖的数百个面的雷达位置。
    std::map<Position, unsigned> dictionary;
    Bytes origins;
    Bytes records;
    if (page.empty()) {
        throw std::invalid_argument("empty frontier page");
    }
    for (const auto &[id, track] : page) {
        if (id >= face_limit || !track.isValid()) {
            throw std::invalid_argument("invalid frontier track");
        }
        append(records, id, id_bytes);
        records.push_back(track.views.size() | (track.dormant ? sleep_bit : 0));
        for (const auto &view : track.views) {
            Position position{};
            std::copy_n(view.origin_m.data(), axes, position.begin());
            const auto entry = dictionary.try_emplace(position, dictionary.size());
            if (entry.second) {
                for (double component : position) {
                    uint64_t bits;
                    std::memcpy(&bits, &component, sizeof(bits));
                    append(origins, bits, sizeof(bits));
                }
            }
            reference(records, entry.first->second, view.mask);
        }
    }

    // 字典在前便于顺序读取，面记录读到块尾。
    Bytes data{version};
    append(data, dictionary.size(), count_bytes);
    data.insert(data.end(), origins.begin(), origins.end());
    data.insert(data.end(), records.begin(), records.end());
    return data;
}

ViewPage unpackViews(const Bytes &data) {
    Reader reader{data};
    if (reader.read(1) != version) {
        throw std::runtime_error("unknown frontier page format");
    }
    const size_t count = reader.read(count_bytes);
    if (!count || count > face_limit * view_slots ||
        count > (data.size() - reader.offset) / pose_bytes) {
        throw std::runtime_error("invalid frontier dictionary");
    }

    // 保留原始双精度位置，避免接近视差阈值时因重启产生不同的投票。
    std::vector<Eigen::Vector3d> origins(count);
    for (auto &origin_m : origins) {
        for (unsigned axis = 0; axis < axes; ++axis) {
            const uint64_t bits = reader.read(sizeof(double));
            std::memcpy(&origin_m[axis], &bits, sizeof(bits));
        }
        if (!origin_m.allFinite()) {
            throw std::runtime_error("invalid frontier position");
        }
    }

    ViewPage page;
    while (reader.offset < data.size()) {
        const FaceId id = reader.read(id_bytes);
        const unsigned flags = reader.read(1);
        const unsigned length = flags & (sleep_bit - 1);
        if (id >= face_limit || length > view_slots || (!page.empty() && id <= page.rbegin()->first)) {
            throw std::runtime_error("invalid frontier face");
        }
        auto &track = page[id];
        track.dormant = flags & sleep_bit;
        track.views.reserve(length);
        for (unsigned index = 0; index < length; ++index) {
            track.views.push_back(reader.view(origins));
        }
        if (!track.isValid()) {
            throw std::runtime_error("invalid frontier coverage");
        }
    }
    if (page.empty()) {
        throw std::runtime_error("missing frontier records");
    }
    return page;
}
} // namespace history
