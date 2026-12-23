#include "frontend/preview.hpp"

namespace motion_planner {

mapping::planning::Verdict checkPreview(const PlanningContext &context) {
    using namespace mapping::planning;
    if (!context.isValid()) {
        return Verdict::Indeterminate;
    }

    // 预览最长只保留到当前地图过期，防止已过时的穿越证据继续显示。
    const auto &view = *context.sample->view;
    const auto &options = context.options;
    const auto &start_m = context.sample->position_m;
    const Query query{view.stampNs() + options.map_timeout_ns,
                      options.evidence_age_ns, options.half_extent_m};
    const auto edge = view.checkSegment(start_m, context.goal_m, query);
    if (edge != Verdict::Clear) {
        return edge;
    }

    // 首版只展示单边走廊，盒内无证或不满足余量时不推断全局无解。
    const auto boxes = view.corridor({start_m, context.goal_m}, options.padding_m, query);
    return boxes ? Verdict::Clear : Verdict::Indeterminate;
}

} // namespace motion_planner
