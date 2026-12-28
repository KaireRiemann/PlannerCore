#include <boundary_mapping/map_view.hpp>
#include <Eigen/Geometry>
#include <algorithm>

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
                                               double padding_m, const Query &query) const {
    if (!start_m.allFinite() || !end_m.allFinite() || !std::isfinite(padding_m) ||
        padding_m <= 0 || !query.isValid()) {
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
    const auto separate = [&](const Position &center_m, double radius_m) {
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
    return result;
}

bool MapView::certifies(const Polytope &region, const Query &query) const {
    return visitRisks(*this, region.bounds, query, [&](const Position &center_m, double radius_m) {
        return excluded(region, center_m, radius_m);
    });
}

}  // namespace mapping::planning
