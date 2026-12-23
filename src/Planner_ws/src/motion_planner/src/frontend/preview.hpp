#pragma once
#include "model/planning_context.hpp"

namespace motion_planner {

/** @brief 在固定版本上检查从扫描时机体位置到目标的直线及余量盒，可并发调用。
 * @param context 按值持有的只读快照和世界系目标。
 * @return 直线与走廊同时通过返回 Clear，确认直线碰撞返回 Blocked，缺证或走廊失败返回 Indeterminate。
 */
mapping::planning::Verdict checkPreview(const PlanningContext &context);

} // namespace motion_planner
