#include "config/navigation.hpp"

namespace motion_planner::navigation {

Settings readSettings(const ros::NodeHandle &node) {
    Settings settings;
    const auto read = [&node](const std::string &key, auto &value) {
        if (!node.getParam(key, value)) {
            throw std::invalid_argument("missing or invalid navigation setting " + key);
        }
    };
    read("variable_exit", settings.variable_exit);
    read("incremental_schedule", settings.incremental_schedule);
    read("pilot_steps", settings.pilot_steps);
    read("polish_steps", settings.polish_steps);
    read("job_solve_limit", settings.job_solve_limit);
    read("channel_limit", settings.channel_limit);
    read("solve_limit", settings.solve_limit);
    read("switch_gain", settings.switch_gain);
    read("horizon_m", settings.search.horizon_m);
    read("ciri_iterations", settings.search.ciri_iterations);
    read("coarse_stride", settings.search.coarse_stride);
    read("max_speed_m_s", settings.max_speed_m_s);
    read("max_acceleration_m_s2", settings.max_acceleration_m_s2);
    read("max_jerk_m_s3", settings.max_jerk_m_s3);
    read("snap_weight", settings.snap_weight);
    read("edge_m", settings.search.edge_m);
    read("expansion_m", settings.search.expansion_m);
    read("max_expanded", settings.search.nodes);
    read("reuse_m", settings.reuse_m);
    read("cruise_m_s", settings.cruise_m_s);
    read("half_extent_m", settings.half_extent_m);
    read("search_margin_m", settings.search_margin_m);
    read("evidence_s", settings.evidence_s);
    read("timeout_s", settings.timeout_s);
    read("lead_s", settings.lead_s);
    read("replan_s", settings.replan_s);
    read("settle_s", settings.settle_s);
    read("tolerance_m", settings.tolerance_m);
    read("tolerance_m_s", settings.tolerance_m_s);
    read("tracking_m", settings.tracking_m);
    read("click_height_m", settings.click_height_m);

    // 校验各时钟预算的相对关系。
    if (!settings.isValid()) {
        throw std::invalid_argument("invalid state-to-state settings");
    }
    return settings;
}

}  // namespace motion_planner::navigation
