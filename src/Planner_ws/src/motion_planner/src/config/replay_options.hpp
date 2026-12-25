#pragma once

#include "optimization/solver/preconditioner.hpp"
#include <string>

namespace motion_planner::optimization {

/** @brief 解析命令行显式给出的评价模式。
 * @param name 稠密、固定叶或分层凸包模式名。
 * @return 对应枚举，非法名称抛参数异常。
 */
inline Mode parseMode(const std::string &name) {
    if (name == "dense") {
        return Mode::Dense;
    }
    if (name == "full") {
        return Mode::FullHull;
    }
    if (name == "tree") {
        return Mode::Hierarchical;
    }
    throw std::invalid_argument("expected dense, full or tree");
}

/** @brief 将命令行预条件策略解析为独立的求解器配置。
 * @param name 显式给出的策略名称。
 * @return 默认标量或指定的结构化度量，未知名称抛参数异常。
 */
inline MetricOptions parseMetric(const std::string &name) {
    MetricOptions options;
    if (name == "scalar") {
        return options;
    }
    if (name == "coupled" || name == "coupled_cached" || name == "coupled_quarter") {
        options.mode = MetricMode::Coupled;
        options.form = trajectory::EnergyForm::Jump;
        options.reuse_coupling = name != "coupled";
        if (name == "coupled_quarter") {
            constexpr double quarter = 0.25;
            options.coupling = quarter;
        }
        return options;
    }
    if (name == "jump" || name == "jump_time") {
        options.form = trajectory::EnergyForm::Jump;
    } else if (name != "gram" && name != "gram_time") {
        throw std::invalid_argument("unknown initial inverse");
    }
    const bool time = name == "jump_time" || name == "gram_time";
    options.mode = time ? MetricMode::SpatialAndTime : MetricMode::Spatial;
    return options;
}

}  // namespace motion_planner::optimization
