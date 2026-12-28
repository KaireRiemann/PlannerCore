#include "runtime/quality.hpp"

namespace forest {
namespace {
using Sweep = std::vector<mapping::planning::SepticPiece>;

/** @brief 转换七次多项式为原生地图扫掠接口的控制多边形。
 * @param curve 已生成的世界系米制轨迹。
 * @return 覆盖所有闭段的控制点副本。
 */
Sweep extract(const Problem::Curve &curve) {
    const opt::Operators extraction(degree, opt::Position, 0);
    Sweep sweep;
    for (const auto &block : curve.normalizedCoefficients()) {
        const opt::Points polygon = extraction.tree.front() * block;
        auto &controls = sweep.emplace_back();
        for (int row = 0; row <= degree; ++row) {
            controls[row] = polygon.row(row).transpose();
        }
    }
    return sweep;
}

/** @brief 二分寻找仍可用原图证明的额外机体半边长，未知与超预算均不放行。
 * @param map 静态地图，调用期借用。
 * @param query 原始米制机体包络与同一观测时刻。
 * @param sweep 全轨迹控制多边形。
 * @return 已证下界（米），上限为原机体半边长，基本机体未通过时为空。
 */
std::optional<double> clearance(const nav::MapView &map, nav::Query query, const Sweep &sweep) {
    constexpr std::size_t split_budget = 64;
    const double body_m = query.half_extent_m;
    const auto clear = [&](double extra_m) {
        query.half_extent_m = body_m + extra_m;
        return std::all_of(sweep.begin(), sweep.end(), [&](const auto &piece) {
            return map.checkMotion(piece, query, split_budget) == nav::Verdict::Clear;
        });
    };
    if (sweep.empty() || !clear(0)) {
        return std::nullopt;
    }

    // 只报告实际获得证书的下界，不将采样最小值或场深度当作几何间隙。
    constexpr double resolution_m = 0.001;
    double lower_m = 0;
    double upper_m = body_m;
    while (upper_m - lower_m > resolution_m) {
        const double mid_m = (upper_m + lower_m) / 2;
        if (clear(mid_m)) {
            lower_m = mid_m;
        } else {
            upper_m = mid_m;
        }
    }
    return lower_m;
}
}

std::optional<double> sweptMargin(const nav::MapView &map, const nav::Query &query,
                                  const Problem::Curve &curve) {
    return clearance(map, query, extract(curve));
}

void writeQuality(std::ostream &stream, const Trial &trial, const Problem &bound,
                  const nav::MapView &map, const nav::Query &query) {
    if (!trial.isValid()) {
        stream << "unverified,,,,,,,,,,\n";
        return;
    }
    const auto &best = *trial.solution.best;
    const auto &state = best.physical;
    Problem::Curve curve;
    curve.generate(state.points_m, bound.head, bound.tail, state.durations_s);
    const auto margin = sweptMargin(map, query, curve);
    if (!margin) {
        stream << "map_reject,,,,,,,,,,\n";
        return;
    }

    // 固定段内网格估计弧长与峰值。超出原绑定的正样本是见证，零不构成证明。
    constexpr int intervals = 128;
    double length_m = 0;
    double outside_m = 0;
    opt::Scales peaks{};
    nav::Position previous = bound.head.col(opt::Position);
    const bool aligned = bound.guide.durations_s.size() == state.durations_s.size();
    for (opt::Index piece = 0; piece < state.durations_s.size(); ++piece) {
        for (int sample = 0; sample <= intervals; ++sample) {
            const double phase = static_cast<double>(sample) / intervals;
            const auto point = curve.evaluate(piece, phase);
            length_m += (point - previous).norm();
            previous = point;
            for (int rank = opt::Velocity; rank < opt::RankCount; ++rank) {
                peaks[rank] = std::max(peaks[rank], curve.evaluate(piece, phase, rank).norm());
            }
            if (aligned) {
                for (const auto &plane : bound.corridors[piece]) {
                    outside_m = std::max(outside_m, plane.normal.dot(point) + plane.offset_m);
                }
            }
        }
    }

    // 仅比较所有实验组共有的时间与物理能量，排除各自的软约束和正则项。
    const double energy = best.terms.energy / bound.policy.weights.energy;
    stream << "ok," << best.iteration << ',' << state.durations_s.sum() << ',' << length_m << ','
           << energy << ',' << best.terms.energy + best.terms.time << ',' << peaks[opt::Velocity]
           << ',' << peaks[opt::Acceleration] << ',' << peaks[opt::Jerk] << ',' << *margin << ',';
    if (aligned) {
        stream << outside_m;
    }
    stream << '\n';
}
}
