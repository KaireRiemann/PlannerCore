#pragma once

#include <boundary_mapping/map_view.hpp>
#include <Eigen/Geometry>
#include <memory>
#include <string>

namespace mapping::planning {

/** 同一激光末时刻的地图与机体位姿。位置为机体参考点，不是雷达光心。 */
struct MapSample {
    std::string map_id;
    std::string frame_id;
    Position position_m = Position::Zero();
    Eigen::Quaterniond orientation = Eigen::Quaterniond::Identity();
    std::shared_ptr<const MapView> view;
    // 仅当上游显式声明子坐标系速度可用时才转到世界系，单位 m/s。
    std::optional<Position> velocity_m_s;
    double mapping_ms = 0.0;
    double snapshot_ms = 0.0;

    /** @brief 检查地图身份、世界位姿与只读版本能否一起交付。
     * @return 已关联有效快照且姿态是单位四元数、可选速度有限时为真。
     */
    bool isValid() const {
        return std::isfinite(mapping_ms) && mapping_ms >= 0 && std::isfinite(snapshot_ms) && snapshot_ms >= 0 &&
               (!velocity_m_s || velocity_m_s->allFinite()) && view && !map_id.empty() && !frame_id.empty() && position_m.allFinite() &&
               orientation.coeffs().allFinite() && orientation.coeffs().isApprox(orientation.normalized().coeffs()) &&
               orientation.squaredNorm() > 0;
    }
};

} // namespace mapping::planning
