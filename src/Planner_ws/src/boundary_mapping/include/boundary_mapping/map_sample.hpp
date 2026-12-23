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

    /** @brief 检查地图身份、世界位姿与只读版本能否一起交付。
     * @return 已关联有效快照且姿态是单位四元数时为真，不推断速度。
     */
    bool isValid() const {
        return view && !map_id.empty() && !frame_id.empty() && position_m.allFinite() &&
               orientation.coeffs().allFinite() && orientation.coeffs().isApprox(orientation.normalized().coeffs()) &&
               orientation.squaredNorm() > 0;
    }
};

} // namespace mapping::planning
