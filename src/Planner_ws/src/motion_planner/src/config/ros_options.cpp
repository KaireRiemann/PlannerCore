#include "config/ros_options.hpp"
#include "config/replay_options.hpp"
#include "config/offline.hpp"
#include "simulation/forest_preview.hpp"

#include <stdexcept>

namespace motion_planner {
namespace {
constexpr std::uint64_t ns_per_ms = 1000000;
constexpr double ms_per_s = 1000.0;
}

Options readOptions(const ros::NodeHandle &node) {
    int timeout_ms = 0;
    int evidence_ms = 0;
    Options options;
    if (!node.getParam("map_timeout_ms", timeout_ms) || timeout_ms <= 0 ||
        !node.getParam("evidence_age_ms", evidence_ms) || evidence_ms <= 0 ||
        !node.getParam("half_extent_m", options.half_extent_m) ||
        !node.getParam("corridor_padding_m", options.padding_m)) {
        throw std::invalid_argument("missing or invalid planner configuration");
    }

    // 整数毫秒先检查符号，再扩展为纳秒，避免负值转换成超长有效期。
    options.map_timeout_ns = ns_per_ms * timeout_ms;
    options.evidence_age_ns = ns_per_ms * evidence_ms;
    if (!options.isValid()) {
        throw std::invalid_argument("check evidence age, vehicle envelope and padding");
    }
    return options;
}

SimulationGoals readSimulationGoals(const ros::NodeHandle &node) {
    SimulationGoals goals;
    if (node.param<std::string>("preview_mode", "line") != "forest_nubs") {
        return goals;
    }
    double height_m = 0.0;
    if (!node.getParam("click_height_m", height_m) || !std::isfinite(height_m)) {
        throw std::invalid_argument("invalid click height");
    }
    goals.click_height_m = height_m;
    if (node.param("auto_goal", false)) {
        Position goal;
        if (!node.getParam("goal_x_m", goal.x()) || !node.getParam("goal_y_m", goal.y())) {
            throw std::invalid_argument("missing forest goal");
        }
        goal.z() = height_m;
        if (!goal.allFinite()) {
            throw std::invalid_argument("invalid forest goal");
        }
        goals.initial_m = goal;
    }
    return goals;
}

PreviewTask readPreviewTask(const ros::NodeHandle &node) {
    const auto mode = node.param<std::string>("preview_mode", "line");
    if (mode == "line") {
        return {};
    }
    if (mode != "forest_nubs") {
        throw std::invalid_argument("unknown preview mode");
    }

    // 独立于直线预览启用，并显式绑定离线对照采用的七次物理约束。
    simulation::ForestOptions options;
    options.policy = optimization::replayPolicy<mapping::planning::septic_degree>();
    options.metric = optimization::parseMetric(node.param<std::string>("metric", "coupled_quarter"));
    node.getParam("segment_m", options.segment_m);
    node.getParam("samples_per_piece", options.samples_per_piece);
    node.getParam("detour_steps", options.detour_steps);
    return simulation::forestPreview(options);
}

double readPeriod(const ros::NodeHandle &node, const Options &options) {
    int period_ms = 0;
    if (!node.getParam("period_ms", period_ms) || period_ms <= 0 ||
        ns_per_ms * period_ms >= options.map_timeout_ns) {
        throw std::invalid_argument("require 0 < period_ms < map_timeout_ms");
    }
    return period_ms / ms_per_s;
}

} // namespace motion_planner
