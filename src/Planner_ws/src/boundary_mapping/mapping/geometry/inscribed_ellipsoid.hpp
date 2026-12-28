#pragma once

#include <boundary_mapping/map_view.hpp>

namespace mapping::planning::ciri {

struct Ellipsoid {
    Position center_m = Position::Zero();
    Eigen::Matrix3d shape_m = Eigen::Matrix3d::Identity();

    /** @brief 世界系单位球仿射变换的可逆性检查，限下三角因子。
     * @return 中心、形状有限且对角线严格正时为真。
     */
    bool isValid() const {
        return center_m.allFinite() && shape_m.allFinite() && shape_m.diagonal().minCoeff() > 0;
    }
};

/** @brief 在给定凸域中以对数障碍牛顿法近似求最大体积内接椭球。
 * @param region 有界世界系半空间交，法向归一。
 * @param interior_m 严格内点（米），通常为种子中点。
 * @return 数值退化时为空，成功返回严格内接的下三角仿射变换。仅依赖本次输入。
 */
std::optional<Ellipsoid> maximizeVolume(const Polytope &region, const Position &interior_m);

}  // namespace mapping::planning::ciri
