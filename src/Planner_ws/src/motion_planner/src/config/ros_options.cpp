#include "config/ros_options.hpp"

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

double readPeriod(const ros::NodeHandle &node, const Options &options) {
    int period_ms = 0;
    if (!node.getParam("period_ms", period_ms) || period_ms <= 0 ||
        ns_per_ms * period_ms >= options.map_timeout_ns) {
        throw std::invalid_argument("require 0 < period_ms < map_timeout_ms");
    }
    return period_ms / ms_per_s;
}

} // namespace motion_planner
