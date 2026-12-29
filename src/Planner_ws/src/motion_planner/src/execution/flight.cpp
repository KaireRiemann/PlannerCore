#include "planning/flight.hpp"
#include <algorithm>

namespace motion_planner::navigation {
mapping::planning::SepticPiece rightPolygon(mapping::planning::SepticPiece polygon, double phase) {
    for (int level = 0; level < degree; ++level) {
        for (int row = 0; row < degree - level; ++row) {
            const Position point = (1.0 - phase) * polygon[row] + phase * polygon[row + 1];
            polygon[row] = point;
        }
    }
    return polygon;
}

namespace {
/** @brief 对右段的闭前缀做连续检查。反向截取右段等价于正向截取左段。
 * @param map 冻结快照。
 * @param settings 包络和证据寿命。
 * @param polygon 以待检区间起点为首端的世界系控制点，按值裁剪。
 * @param fraction 需要覆盖的比例，范围 (0,1]。
 * @param until_s 本次检查最晚使用时刻，ROS 秒。
 * @return 整个区间的 Mapping 扫掠结论。
 */
Verdict sweep(const MapView &map, const Settings &settings, mapping::planning::SepticPiece polygon,
              double fraction, double until_s) {
    constexpr std::size_t split_budget = 64;
    if (fraction < 1.0) {
        std::reverse(polygon.begin(), polygon.end());
        polygon = rightPolygon(polygon, 1.0 - fraction);
        std::reverse(polygon.begin(), polygon.end());
    }
    const Query query{static_cast<std::uint64_t>(std::ceil(until_s * ns_per_s)),
                      static_cast<std::uint64_t>(settings.evidence_s * ns_per_s), settings.half_extent_m};
    return map.checkMotion(polygon, query, split_budget);
}
}  // namespace

bool Flight::isValid() const {
    if (!std::isfinite(exit_speed_m_s) || exit_speed_m_s < 0 ||
        (exit_speed_m_s > 0 && (braking || route.final || ends_s.size() < 2))) {
        return false;
    }
    if (!route.isValid() || coefficients.size() != route.regions.size() || polygons.size() != coefficients.size() ||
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
    return evaluateOffset(stamp_s - start_s);
}

State Flight::evaluateOffset(double stamp_s) const {
    // 归一化幂基以 Horner 法求各阶导数，结点由右段负责。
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

Position Flight::snap(double offset_s) const {
    const auto next = std::upper_bound(ends_s.begin(), ends_s.end(), offset_s);
    const std::size_t piece = next == ends_s.end() ? ends_s.size() - 1 : next - ends_s.begin();
    const double begin_s = piece ? ends_s[piece - 1] : 0;
    const double span_s = ends_s[piece] - begin_s;
    const double phase = std::clamp((offset_s - begin_s) / span_s, 0.0, 1.0);

    // 幂基按归一化相位求四次导数，最后还原物理秒。
    constexpr int rank = Jerk + 1;
    Position result = Position::Zero();
    for (int power = degree; power >= rank; --power) {
        const int factor = power * (power - 1) * (power - 2) * (power - 3);
        result = phase * result + factor * coefficients[piece].row(power).transpose();
    }
    return result / std::pow(span_s, rank);
}

double Flight::remainingLengthM(double switch_s) const {
    double begin_s = std::max(switch_s, start_s);
    Position previous = evaluate(begin_s).col(Location);
    double distance_m = 0;

    // 跳过已执行段，按次数的两倍均分各剩余参数区间，避免只看端点漏掉段内绕行。
    constexpr int intervals = 2 * degree;
    for (const double offset_s : ends_s) {
        const double end_s = start_s + offset_s;
        if (end_s <= begin_s) {
            continue;
        }
        for (int index = 1; index <= intervals; ++index) {
            const double stamp_s = begin_s + (end_s - begin_s) * index / intervals;
            const Position point = evaluate(stamp_s).col(Location);
            distance_m += (point - previous).norm();
            previous = point;
        }
        begin_s = end_s;
    }
    return distance_m;
}

Verdict Flight::review(const MapView &map, const Settings &settings, double now_s) const {
    double begin_s = start_s;
    for (std::size_t piece = 0; piece < ends_s.size(); ++piece) {
        const double end_s = start_s + ends_s[piece];
        if (end_s > now_s) {
            const double phase = std::max(0.0, (now_s - begin_s) / (end_s - begin_s));
            const auto result = sweep(map, settings, rightPolygon(polygons[piece], phase), 1.0, end_s);
            if (result != Verdict::Clear) {
                return result;
            }
        }
        begin_s = end_s;
    }
    return Verdict::Clear;
}

Forecast Flight::forecast(const MapView &map, const Settings &settings, double now_s) const {
    int reused = 0;
    return updateForecast(map, settings, now_s, nullptr, reused);
}

Forecast Flight::updateForecast(const MapView &map, const Settings &settings, double now_s,
                                const MapView *prior, int &reused) const {
    reused = 0;
    double begin_s = start_s;
    for (std::size_t piece = 0; piece < ends_s.size(); ++piece) {
        const double end_s = start_s + ends_s[piece];
        const double from_s = std::max(begin_s, now_s);
        const double duration_s = end_s - begin_s;
        begin_s = end_s;
        if (end_s <= from_s) {
            continue;
        }
        // 固定段末查询，时间前进只缩小剩余子曲线。旧证据寿命没有延长。
        if (prior) {
            const auto &controls = polygons[piece];
            Box region{controls.front(), controls.front()};
            for (const auto &point : controls) {
                region.lower_m = region.lower_m.cwiseMin(point);
                region.upper_m = region.upper_m.cwiseMax(point);
            }
            const Query query{static_cast<std::uint64_t>(std::ceil(end_s * ns_per_s)),
                              static_cast<std::uint64_t>(settings.evidence_s * ns_per_s), settings.half_extent_m};
            if (map.preserves(*prior, region, query)) {
                ++reused;
                continue;
            }
        }
        const double phase = 1.0 - (end_s - from_s) / duration_s;
        const auto right = rightPolygon(polygons[piece], phase);
        Forecast result{sweep(map, settings, right, 1.0, end_s), from_s, end_s};
        if (result.verdict == Verdict::Clear) {
            continue;
        }

        // 每次从同一起点复核完整前缀，避免把局部缺证跨过去。精度取一个控制周期。
        while (result.interval_end_s - result.clear_until_s > control_period_s) {
            const double middle_s = result.clear_until_s + (result.interval_end_s - result.clear_until_s) / 2.0;
            const double fraction = (middle_s - from_s) / (end_s - from_s);
            const auto verdict = sweep(map, settings, right, fraction, middle_s);
            if (verdict == Verdict::Clear) {
                result.clear_until_s = middle_s;
            } else {
                result.interval_end_s = middle_s;
                result.verdict = verdict;
            }
        }
        return result;
    }
    return {Verdict::Clear, begin_s, begin_s};
}

}  // namespace motion_planner::navigation
