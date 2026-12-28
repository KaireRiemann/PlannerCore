#pragma once
#include "frontend/search/local_route.hpp"
#include <memory>

namespace DiffCorridor {
class Corridor;
}

namespace forest {
namespace nav = motion_planner::navigation;
using Field = std::shared_ptr<const DiffCorridor::Corridor>;

/** @brief 在同一静态快照上导入全部 CIRI 凸域，拒绝缺证、输入错误和审计失败。
 * @param map 只读世界系地图，调用期借用。
 * @param query 固定使用时刻及机体外包半边长（米）。
 * @param route 原始 CIRI 折线及各弦凸域。
 * @return 成功时共享持有冻结场，失败抛异常。
 */
Field buildField(const nav::MapView &map, const nav::Query &query, const nav::Route &route);
}
