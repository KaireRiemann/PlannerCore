#pragma once
#include "boundary_codec.hpp"
#include <Eigen/Core>
#include <map>

namespace history {
constexpr unsigned view_slots = 8;
constexpr unsigned face_directions = 6;
using FaceId = uint16_t;
struct View {
    Eigen::Vector3d origin_m = Eigen::Vector3d::Zero();
    unsigned mask = 0;
};
struct Track {
    std::vector<View> views;
    bool dormant = false;
    /** @brief 校验观测容量、世界系视点和子面位图。
     * @return 仅有完整证据的非空记录可落盘。
     */
    bool isValid() const;
};
using ViewPage = std::map<FaceId, Track>;

/** @brief 以自由侧块内列号、高度和有向法向编码，支持负世界坐标。
 * @param cell 自由侧世界粗格。
 * @param direction 六向编号，按负正 X、Y、Z 排列。
 * @return 块内唯一的面号，非法方向抛异常。
 */
FaceId faceId(Index cell, int direction);
/** @brief 编码单块稀疏观测，共享相同世界视点，使用小端双精度坐标。
 * @param page 非空记录集合。
 * @return 独立字节串，非法输入抛异常。
 */
Bytes packViews(const ViewPage &page);
/** @brief 读取一个块的观测并检查长度、版本和字典引用。
 * @param data 单块二进制内容。
 * @return 独立观测页，非法编码抛异常，禁止部分恢复。
 */
ViewPage unpackViews(const Bytes &data);
} // namespace history
