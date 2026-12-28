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

/** @brief 在保护折线的局部闭盒中直接生成并审计原生场，完全不读取 CIRI 凸域。
 * @param map 世界系单层冻结地图。
 * @param query 固定机体半边长及证据时刻。
 * @param guide_m 已通过地图检查的米制折线。
 * @return 自持有的场，生成或审计失败抛异常。
 */
Field generateField(const nav::MapView &map, const nav::Query &query, const nav::Path &guide_m);

/** @brief 提取不可变场的实际单元数。
 * @param field 本轮冻结场。
 * @return 主辅单元总数，未建场返回零。
 */
std::size_t cellCount(const Field &field);
}
