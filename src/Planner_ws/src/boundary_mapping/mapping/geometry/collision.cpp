#include <boundary_mapping/map_view.hpp>

#include <algorithm>
#include <limits>

namespace mapping::planning {
namespace {
using Segment = std::array<Position, 2>;

/** @brief 用各轴闭区间裁剪线段，保留边、角和端点接触。
 * @param segment 世界系线段（m），允许退化为点。
 * @param box 已按机体包络膨胀的体素闭盒（m）。
 * @return 存在公共参数时为真，平行轴单独判断以免除零。
 */
bool intersects(const Segment &segment, const Box &box) {
    const Position delta_m = segment.back() - segment.front();
    double enter = 0;
    double leave = 1;
    for (Eigen::Index axis = 0; axis < delta_m.size(); ++axis) {
        const double start_m = segment.front()(axis);
        const double step_m = delta_m(axis);
        if (step_m == 0) {
            if (start_m < box.lower_m(axis) || start_m > box.upper_m(axis)) {
                return false;
            }
            continue;
        }
        const double first = (box.lower_m(axis) - start_m) / step_m;
        const double last = (box.upper_m(axis) - start_m) / step_m;
        enter = std::max(enter, std::min(first, last));
        leave = std::min(leave, std::max(first, last));
        if (enter > leave) {
            return false;
        }
    }
    return true;
}

/** @brief de Casteljau 中点二分，两个子段共享同一曲线中点。
 * @param piece 世界控制点（m），按值暂存每层插值。
 * @param[out] left 前半段控制点，必须独立于后半段。
 * @param[out] right 后半段控制点。
 */
template<typename Piece>
void split(Piece piece, Piece &left, Piece &right) {
    for (std::size_t level = 0; level < piece.size(); ++level) {
        const auto last = piece.size() - 1 - level;
        left[level] = piece.front();
        right[last] = piece[last];
        for (std::size_t index = 0; index < last; ++index) {
            const Position midpoint = 0.5 * piece[index] + 0.5 * piece[index + 1];
            piece[index] = midpoint;
        }
    }
}

/** @brief 区分整段覆盖、曲线端点碰撞见证和待细分区间。
 * @param view 固定地图版本，调用期间只读。
 * @param piece 单段控制点（世界系 m）。
 * @param query 覆盖全段的时效与机体包络。
 * @return 包围盒完全通过或端点确认碰撞时返回对应结论，否则需要继续细分。
 */
template<typename Piece>
Verdict classifyPiece(const MapView &view, const Piece &piece, const Query &query) {
    Box hull{piece.front(), piece.front()};
    for (const auto &point : piece) {
        hull.lower_m = hull.lower_m.cwiseMin(point);
        hull.upper_m = hull.upper_m.cwiseMax(point);
    }
    if (view.checkRegion(hull, query) == Verdict::Clear) {
        return Verdict::Clear;
    }

    // 控制点可以离开曲线，只有曲线上的见证才能确认碰撞。
    for (const auto &point : {piece.front(), piece.back()}) {
        if (view.checkSegment(point, point, query) == Verdict::Blocked) {
            return Verdict::Blocked;
        }
    }
    return Verdict::Indeterminate;
}


/** @brief 共享五次和七次静态曲线的保守细分检查。
 * @param view 调用期只读地图。
 * @param controls_m 同一世界系下的控制点（米）。
 * @param query 整个扫掠区间的最晚使用时间及机体包络。
 * @param split_budget 全部子树共享的二分预算。
 * @return 全部区域通过时为 Clear，端点确认命中时为 Blocked，否则为 Indeterminate。
 */
template<typename Piece>
Verdict checkSweep(const MapView &view, const Piece &controls_m, const Query &query,
                   std::size_t split_budget) {
    if (!query.isValid() || query.until_ns < view.stampNs()) {
        return Verdict::Indeterminate;
    }
    for (const auto &point : controls_m) {
        if (!point.allFinite()) {
            return Verdict::Indeterminate;
        }
    }

    // 深度优先、先左后右。全局预算限制总工作量而非每个子树的深度。
    std::vector<Piece> pending{controls_m};
    while (!pending.empty()) {
        const auto piece = pending.back();
        pending.pop_back();
        const auto verdict = classifyPiece(view, piece, query);
        if (verdict == Verdict::Clear) {
            continue;
        }
        if (verdict == Verdict::Blocked || !split_budget) {
            return verdict;
        }
        --split_budget;
        Piece left;
        Piece right;
        split(piece, left, right);
        pending.push_back(right);
        pending.push_back(left);
    }
    return Verdict::Clear;
}

} // namespace

Verdict MapView::scan(const Box &region, const Query &query,
                      const std::optional<Segment> &segment) const {
    if (!region.isValid() || !query.isValid() || query.until_ns < stamp_ns_) {
        return Verdict::Indeterminate;
    }

    // 闭盒接触窗口外部也缺少证据。用地图尺度留出浮点运算舍入余量。
    const Box window = bounds();
    const double scale_m = std::max(window.lower_m.cwiseAbs().maxCoeff(),
                                    window.upper_m.cwiseAbs().maxCoeff());
    constexpr double rounding_units = 16;
    const double tolerance_m = rounding_units * std::numeric_limits<double>::epsilon() * scale_m;
    const Position margin = Position::Constant(query.half_extent_m + tolerance_m);
    const Position low_m = region.lower_m - margin;
    const Position high_m = region.upper_m + margin;
    const auto first = locate(low_m);
    const auto last = locate(high_m);
    if (!first || !last || (low_m.array() <= window.lower_m.array()).any() ||
        (high_m.array() >= window.upper_m.array()).any()) {
        return Verdict::Indeterminate;
    }

    // 沿线段时再作逐格裁剪，避免将斜线包围盒内无关的未知格算作障碍。
    const auto classify = [&](const GridIndex &grid) {
        const auto cell = inspect(grid, query);
        if (cell == Cell::Free) {
            return Verdict::Clear;
        }
        const Position corner_m = grid.cast<double>() * resolution_m_;
        const Position far_m = corner_m + Position::Constant(resolution_m_);
        const Box expanded{corner_m - margin, far_m + margin};
        if (segment && !intersects(*segment, expanded)) {
            return Verdict::Clear;
        }
        const bool blocked = cell == Cell::Occupied || cell == Cell::RecentHit;
        return blocked ? Verdict::Blocked : Verdict::Indeterminate;
    };

    // 盒内只要存在无证格便不能返回 Clear，仍继续检查已知碰撞。
    Verdict result = Verdict::Clear;
    for (int z = first->z(); z <= last->z(); ++z) {
        for (int y = first->y(); y <= last->y(); ++y) {
            for (int x = first->x(); x <= last->x(); ++x) {
                const auto verdict = classify({x, y, z});
                if (verdict == Verdict::Blocked) {
                    return verdict;
                }
                if (verdict == Verdict::Indeterminate) {
                    result = verdict;
                }
            }
        }
    }
    return result;
}

Verdict MapView::checkSegment(const Position &start_m, const Position &end_m,
                              const Query &query) const {
    if (!start_m.allFinite() || !end_m.allFinite()) {
        return Verdict::Indeterminate;
    }
    const Box range{start_m.cwiseMin(end_m), start_m.cwiseMax(end_m)};
    return scan(range, query, Segment{start_m, end_m});
}

Verdict MapView::checkRegion(const Box &region, const Query &query) const {
    return scan(region, query, std::nullopt);
}

Verdict MapView::checkMotion(const BezierPiece &controls_m, const Query &query,
                             std::size_t split_budget) const {
    return checkSweep(*this, controls_m, query, split_budget);
}

Verdict MapView::checkMotion(const SepticPiece &controls_m, const Query &query,
                             std::size_t split_budget) const {
    return checkSweep(*this, controls_m, query, split_budget);
}

} // namespace mapping::planning
