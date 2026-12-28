#include <boundary_mapping/map_view.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include "geometry/inscribed_ellipsoid.hpp"

namespace mapping::planning {
namespace {
// 将数值间隔留在障碍侧，避免相邻闭格在浮点运算中被误判为分离。
constexpr double clearance_m = 1e-6;

/** @brief 按世界格枚举外盒内所有非自由格的膨胀立方体，供构造和复核共用。
 * @param map 同一版本的只读快照。
 * @param bounds 参考点候选范围（米）。
 * @param query 含时效和机体半边长。
 * @param separate 同步处理格心和膨胀半边长（米），返回是否已严格分离。
 * @return 越窗、非法输入或任一格无法排除时为假。
 */
template<class Visitor>
bool visitRisks(const MapView &map, const Box &bounds, const Query &query, Visitor separate) {
    if (!bounds.isValid() || !query.isValid() || query.until_ns < map.stampNs()) {
        return false;
    }
    const double resolution_m = map.resolutionM();
    const Position margin = Position::Constant(query.half_extent_m + clearance_m);
    const auto first = map.locate(bounds.lower_m - margin);
    const auto last = map.locate(bounds.upper_m + margin);
    if (!first || !last) {
        return false;
    }

    // 保留未知和证据过期的格，不能依赖已占据点云近似自由空间。
    const double radius_m = resolution_m / 2 + query.half_extent_m;
    for (int z = first->z(); z <= last->z(); ++z) {
        for (int y = first->y(); y <= last->y(); ++y) {
            for (int x = first->x(); x <= last->x(); ++x) {
                const GridIndex grid{x, y, z};
                if (map.inspect(grid, query) != Cell::Free && !separate(*map.center(grid), radius_m)) {
                    return false;
                }
            }
        }
    }
    return true;
}

/** @brief 以体素最小投影验证是否已被任一半空间排除。
 * @param region 候选参考点区域，外盒之外由枚举边界排除。
 * @param center_m 风险格心（米）。
 * @param radius_m 风险格加机体后的半边长（米）。
 * @return 存在严格分离面时为真。
 */
bool excluded(const Polytope &region, const Position &center_m, double radius_m) {
    for (const auto &cut : region.cuts) {
        const double support_m = radius_m * cut.normal.lpNorm<1>();
        if (cut.normal.dot(center_m) - support_m > cut.limit_m) {
            return true;
        }
    }
    return false;
}

/** @brief 在椭球度量下求膨胀格最近点的分离方向，用坐标下降约束在三轴闭区间。
 * @param metric 世界坐标下的逆形状平方矩阵。
 * @param delta_m 障碍格心相对椭球中心的位移，米。
 * @param radius_m 障碍立方体半边长，米。
 * @return 指向障碍的法向，退化时由种子分离轴补足。
 */
Position tangent(const Eigen::Matrix3d &metric, const Position &delta_m, double radius_m) {
    Position point = delta_m;
    constexpr int projection_sweeps = 5;
    for (int pass = 0; pass < projection_sweeps; ++pass) {
        for (int axis = 0; axis < point.size(); ++axis) {
            const double target = point(axis) - metric.row(axis).dot(point) / metric(axis, axis);
            point(axis) = std::clamp(target, delta_m(axis) - radius_m, delta_m(axis) + radius_m);
        }
    }
    return (metric * point).normalized();
}

/** @brief CIRI 在椭球坐标中按距离处理风险格，分离面同时保护种子两端。
 * @param[in,out] region 以上一轮凸域为初始可行解，成功才替换全部切面。
 * @param risks 膨胀前风险格心，世界系米。
 * @param radius_m 格子与机体合成半边长（米）。
 * @param start_m 线段种子起点（米）。
 * @param end_m 线段种子终点（米）。
 * @return 椭球退化或无法严格分离时为假。
 */
bool refine(Polytope &region, const std::vector<Position> &risks, double radius_m,
            const Position &start_m, const Position &end_m) {
    const auto ellipsoid = ciri::maximizeVolume(region, (start_m + end_m) / 2);
    if (!ellipsoid || !ellipsoid->isValid()) {
        return false;
    }
    const auto &center = ellipsoid->center_m;
    const Eigen::Matrix3d inverse = ellipsoid->shape_m.inverse();
    const Eigen::Matrix3d metric = inverse.transpose() * inverse;
    if (!metric.allFinite()) {
        return false;
    }

    // 保留初始走廊在整条种子周围的内切半径，避免迭代侵蚀相邻段的公共球。
    double overlap_m = std::numeric_limits<double>::infinity();
    for (const auto &plane : region.cuts) {
        const double projection = std::max(plane.normal.dot(start_m), plane.normal.dot(end_m));
        overlap_m = std::min(overlap_m, plane.limit_m - projection);
    }

    // 由近到远剪裁；已经完全位于外侧的格不再生成冗余面。
    struct RankedCell {
        Position point_m;
        double distance_squared;
    };
    std::vector<RankedCell> ordered;
    ordered.reserve(risks.size());
    for (const auto &point : risks) {
        ordered.push_back({point, (inverse * (point - center)).squaredNorm()});
    }
    std::sort(ordered.begin(), ordered.end(), [](const RankedCell &left, const RankedCell &right) {
        return left.distance_squared < right.distance_squared;
    });
    Polytope next{region.bounds, {}};
    for (const auto &cell : ordered) {
        const auto &point = cell.point_m;
        if (excluded(next, point, radius_m)) {
            continue;
        }

        // 若切面切到种子或上轮椭球，取上轮覆盖该格的支撑方向，向障碍平移至相切。
        Position normal = tangent(metric, point - center, radius_m);
        const auto support = [&](const Position &axis) {
            return point.dot(axis) - radius_m * axis.lpNorm<1>();
        };
        const double seed = std::max(normal.dot(start_m), normal.dot(end_m));
        const double ball = normal.dot(center) + (ellipsoid->shape_m.transpose() * normal).norm();
        if (!normal.allFinite() || support(normal) <= std::max(seed + overlap_m, ball) + clearance_m) {
            const auto previous = std::find_if(region.cuts.begin(), region.cuts.end(), [&](const Facet &cut) {
                return support(cut.normal) > cut.limit_m;
            });
            if (previous == region.cuts.end()) {
                return false;
            }
            next.cuts.push_back(*previous);
            continue;
        }
        next.cuts.push_back({normal, support(normal) - clearance_m});
    }
    if (!next.contains(start_m) || !next.contains(end_m)) {
        return false;
    }
    region = std::move(next);
    return true;
}

}  // namespace

bool Polytope::contains(const Position &point_m) const {
    if (!point_m.allFinite() || (point_m.array() < bounds.lower_m.array()).any() ||
        (point_m.array() > bounds.upper_m.array()).any()) {
        return false;
    }
    return std::all_of(cuts.begin(), cuts.end(), [&](const Facet &cut) {
        return cut.normal.dot(point_m) <= cut.limit_m;
    });
}

std::optional<Polytope> MapView::inflatePolytope(const Position &start_m, const Position &end_m,
                                               double padding_m, const Query &query, int iterations) const {
    if (!start_m.allFinite() || !end_m.allFinite() || !std::isfinite(padding_m) ||
        padding_m <= 0 || iterations < 1 || !query.isValid()) {
        return std::nullopt;
    }

    // 线段与立方体的分离轴为三个坐标轴和边方向与坐标轴的叉积。
    const Position edge = end_m - start_m;
    const Position midpoint = (start_m + end_m) / 2;
    std::vector<Position> axes;
    for (int axis = 0; axis < Position::RowsAtCompileTime; ++axis) {
        axes.push_back(Position::Unit(axis));
        const Position cross = edge.cross(Position::Unit(axis));
        if (cross.norm() > clearance_m) {
            axes.push_back(cross.normalized());
        }
    }

    // 先限定工作域，再把风险格在各分离轴上的近支撑面向种子收缩。
    const Position pad = Position::Constant(padding_m);
    const Position inset = Position::Constant(query.half_extent_m + 2 * clearance_m);
    Polytope result;
    result.bounds.lower_m = (start_m.cwiseMin(end_m) - pad).cwiseMax(bounds().lower_m + inset);
    result.bounds.upper_m = (start_m.cwiseMax(end_m) + pad).cwiseMin(bounds().upper_m - inset);
    if (!result.contains(start_m) || !result.contains(end_m)) {
        return std::nullopt;
    }
    std::vector<Position> risks;
    const auto separate = [&](const Position &center_m, double radius_m) {
        risks.push_back(center_m);
        if (excluded(result, center_m, radius_m)) {
            return true;
        }
        Facet best;
        double gap_m = clearance_m;
        for (const auto &axis : axes) {
            const Position normal = axis.dot(center_m - midpoint) < 0 ? -axis : axis;
            const double limit_m = normal.dot(center_m) - radius_m * normal.lpNorm<1>();
            const double gap = limit_m - std::max(normal.dot(start_m), normal.dot(end_m));
            if (gap > gap_m) {
                best = {normal, limit_m - clearance_m};
                gap_m = gap;
            }
        }
        if (gap_m <= clearance_m) {
            return false;
        }

        // 合并同向面，平面数量由种子方向决定，与障碍格数无关。
        for (auto &cut : result.cuts) {
            if (cut.normal == best.normal) {
                cut.limit_m = std::min(cut.limit_m, best.limit_m);
                return true;
            }
        }
        result.cuts.push_back(best);
        return true;
    };
    if (!visitRisks(*this, result.bounds, query, separate)) {
        return std::nullopt;
    }
    // 初始分离给出严格可行的种子凸域，后续按内接椭球交替优化。最终独立整域复核。
    for (int pass = 1; pass < iterations && !risks.empty(); ++pass) {
        if (!refine(result, risks, resolution_m_ / 2 + query.half_extent_m, start_m, end_m)) {
            break;
        }
    }
    if (!certifies(result, query)) {
        return std::nullopt;
    }
    return result;
}

bool MapView::certifies(const Polytope &region, const Query &query) const {
    return visitRisks(*this, region.bounds, query, [&](const Position &center_m, double radius_m) {
        return excluded(region, center_m, radius_m);
    });
}

}  // namespace mapping::planning
