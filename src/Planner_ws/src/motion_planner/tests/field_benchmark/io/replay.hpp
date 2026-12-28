#pragma once
#include "frontend/search/local_route.hpp"
#include <functional>
#include <string>

namespace forest {
namespace nav = motion_planner::navigation;
using Visit = std::function<void(int, const nav::MapView &, const nav::Position &)>;

/** @brief 顺序融合世界系扫描，逐次传出冻结地图，短读或时序异常抛异常。
 * @param file 由 export.py 写入的逐帧点云文件。
 * @param visit 同步接收帧号、仅调用期借用的地图和传感器位置（米）。
 * @param every_frame 为真时每次融合后调用，默认仅回放固定评测帧。
 */
void replay(const std::string &file, const Visit &visit, bool every_frame = false);
}
