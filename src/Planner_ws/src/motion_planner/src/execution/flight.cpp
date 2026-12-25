#include "planning/flight.hpp"
#include <algorithm>

namespace motion_planner::navigation {
namespace {

/** @brief 用 de Casteljau 精确截取当前曲线的右段，已飞过的区域不再需要证据。
 * @param polygon 原始七次世界系控制点，按值复制。
 * @param phase 当前段归一化进度，取值 [0,1]。
 * @return 剩余曲线的世界控制点，距离单位米。
 */
mapping::planning::SepticPiece suffix(mapping::planning::SepticPiece polygon, double phase) {
    for (int level = 0; level < degree; ++level) {
        for (int row = 0; row < degree - level; ++row) {
            const Position point = (1.0 - phase) * polygon[row] + phase * polygon[row + 1];
            polygon[row] = point;
        }
    }
    return polygon;
}
}  // namespace

bool Flight::isValid() const {
    if (!route.isValid() || coefficients.size() != route.boxes.size() || polygons.size() != coefficients.size() ||
        ends_s.size() != coefficients.size() || generation == 0 || !(start_s > 0.0)) {
        return false;
    }
    double previous_s = 0.0;
    for (std::size_t piece = 0; piece < ends_s.size(); ++piece) {
        if (!std::isfinite(ends_s[piece]) || ends_s[piece] <= previous_s || !coefficients[piece].allFinite()) {
            return false;
        }
        previous_s = ends_s[piece];
    }
    return true;
}

State Flight::evaluate(double stamp_s) const {
    // 归一化幂基以 Horner 法求各阶导数，结点由右段负责。
    stamp_s -= start_s;
    const auto next = std::upper_bound(ends_s.begin(), ends_s.end(), stamp_s);
    const std::size_t piece = next == ends_s.end() ? ends_s.size() - 1 : next - ends_s.begin();
    const double begin_s = piece == 0 ? 0.0 : ends_s[piece - 1];
    const double span_s = ends_s[piece] - begin_s;
    const double phase = std::clamp((stamp_s - begin_s) / span_s, 0.0, 1.0);
    State state = State::Zero();
    for (int rank = Location; rank <= Jerk; ++rank) {
        for (int power = degree; power >= rank; --power) {
            double multiplier = 1.0;
            for (int order = 0; order < rank; ++order) {
                multiplier *= (power - order) / span_s;
            }
            state.col(rank) *= phase;
            state.col(rank) += multiplier * coefficients[piece].row(power).transpose();
        }
    }
    return state;
}

Verdict Flight::review(const MapView &map, const Settings &settings, double now_s) const {
    constexpr std::size_t split_budget = 64;
    double begin_s = start_s;
    for (std::size_t piece = 0; piece < ends_s.size(); ++piece) {
        const double end_s = start_s + ends_s[piece];
        if (end_s > now_s) {
            const double phase = std::max(0.0, (now_s - begin_s) / (end_s - begin_s));
            const Query query{static_cast<std::uint64_t>(std::ceil(end_s * ns_per_s)),
                              static_cast<std::uint64_t>(settings.evidence_s * ns_per_s), settings.half_extent_m};
            const auto result = map.checkMotion(suffix(polygons[piece], phase), query, split_budget);
            if (result != Verdict::Clear) {
                return result;
            }
        }
        begin_s = end_s;
    }
    return Verdict::Clear;
}

}  // namespace motion_planner::navigation
