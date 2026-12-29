#include "frontend/channel/diversity.hpp"
#include "planning/selection.hpp"
#include <algorithm>

namespace motion_planner::navigation {
namespace {

/** @brief 归一化七次幂基的四次导数，保留对归一化时间的导数。
 * @param coefficients 世界位置（米）的升幂系数。
 * @param phase 段内归一化时间。
 * @return 归一化 snap 的平方范数，单位平方米。
 */
double squaredSnap(const Flight::Polynomial &coefficients, double phase) {
    constexpr int order = Jerk + 1;
    Position snap = Position::Zero();
    for (int power = degree; power >= order; --power) {
        double multiplier = 1;
        for (int index = 0; index < order; ++index) {
            multiplier *= power - index;
        }
        snap *= phase;
        snap += multiplier * coefficients.row(power).transpose();
    }
    return snap.squaredNorm();
}

/** @brief 四点 Gauss-Legendre 精确积分六次多项式，含任意裁剪首段。
 * @param flight 已验证分段时间的世界系七次样条。
 * @param elapsed_s 相对轨迹起点的秒数。
 * @return 剩余 snap 平方积分（平方米每秒七次方）。
 */
double energy(const Flight &flight, double elapsed_s) {
    constexpr double inner = 0.3399810435848563;
    constexpr double outer = 0.8611363115940526;
    constexpr double inner_weight = 0.6521451548625461;
    constexpr double outer_weight = 1 - inner_weight;
    double result = 0;
    double begin_s = 0;
    for (std::size_t piece = 0; piece < flight.ends_s.size(); ++piece) {
        const double end_s = flight.ends_s[piece];
        const double span_s = end_s - begin_s;
        const double half = std::clamp((end_s - elapsed_s) / span_s, 0.0, 1.0) / 2;
        begin_s = end_s;
        if (half == 0) {
            continue;
        }

        // 对称节点成对求值。四阶导数平方带来八次逆幂，积分补回一次物理时长。
        const auto pair_sum = [&](double node) {
            const auto &coefficients = flight.coefficients[piece];
            return squaredSnap(coefficients, 1 - half - node * half) +
                   squaredSnap(coefficients, 1 - half + node * half);
        };
        const double integral = inner_weight * pair_sum(inner) + outer_weight * pair_sum(outer);
        result += half * integral / std::pow(span_s, degree);
    }
    return result;
}

}  // namespace

Path remainingPath(const Flight &flight, double switch_s) {
    double begin_s = std::max(switch_s, flight.start_s);
    Path points{flight.evaluate(begin_s).col(Location)};
    for (const double relative_s : flight.ends_s) {
        const double end_s = flight.start_s + relative_s;
        if (end_s <= begin_s) {
            continue;
        }
        for (int sample = 1; sample <= degree; ++sample) {
            const double stamp_s = begin_s + (end_s - begin_s) * sample / degree;
            points.push_back(flight.evaluate(stamp_s).col(Location));
        }
        begin_s = end_s;
    }
    return points;
}

Quality quality(const Flight &flight, const Request &job, const Settings &settings) {
    Quality value;
    const double elapsed_s = std::max(0.0, job.switch_s - flight.start_s);
    const double duration_s = std::max(0.0, flight.ends_s.back() - elapsed_s);
    value.length_m = flight.remainingLengthM(job.switch_s);
    value.snap_energy = energy(flight, elapsed_s);

    // 后续按巡航估计飞行时间和弧长。未用窗口用进展缺口衡量，避免抵消真实弧长。
    const double remaining_m = (flight.route.guide_m.back() - job.goal_m).norm();
    const double direct_m = (job.goal_m - job.head.col(Location)).norm();
    const double horizon_m = std::min(settings.search.horizon_m, direct_m);
    const double missing_m = std::max(0.0, horizon_m - (direct_m - remaining_m));
    // 累计实际后退距离。额外代价按退出后再返回该进度的往返距离计算。
    double retreat_m = 0;
    double previous_m = direct_m;
    for (const auto &point : remainingPath(flight, job.switch_s)) {
        const double distance_m = (point - job.goal_m).norm();
        retreat_m += std::max(0.0, distance_m - previous_m);
        previous_m = distance_m;
    }
    const double equivalent_m = value.length_m + 2 * remaining_m + missing_m + 2 * retreat_m;
    value.cost_s = duration_s + equivalent_m / settings.cruise_m_s +
                   settings.snap_weight * value.snap_energy / time_weight;

    // 额外余量仅用于排序。远端贴边还有时间绕开，近端贴边会消耗反应和停车时域。
    auto padded = settings;
    padded.half_extent_m += settings.search_margin_m / 2;
    const auto report = flight.forecast(*job.sample->view, padded, job.switch_s);
    const double reserve_s = settings.lead_s + settings.replan_s +
        settings.max_speed_m_s / settings.max_acceleration_m_s2 +
        settings.max_acceleration_m_s2 / settings.max_jerk_m_s3;
    const double clear_s = report.clear_until_s - job.switch_s;
    value.extra_clearance = report.verdict == Verdict::Clear || clear_s >= reserve_s;
    if (report.verdict != Verdict::Clear) {
        value.cost_s += job.sample->view->resolutionM() / settings.cruise_m_s;
        value.cost_s += std::max(0.0, std::min(duration_s, reserve_s) - clear_s);
    }
    return value;
}

Incumbent inspectActive(const Request &job, const Settings &settings) {
    Incumbent active;
    const auto &old = job.previous;
    if (!old || old->generation != job.generation || old->braking || !old->isValid()) {
        return active;
    }
    active.path_m = remainingPath(*old, job.switch_s);
    const double next_s = job.switch_s + settings.replan_s + handoff_guard_s;
    if (job.reuse_until_s || old->start_s + old->ends_s.back() <= next_s ||
        old->review(*job.sample->view, settings, job.switch_s) != Verdict::Clear) {
        return active;
    }

    // review 直接对原曲线分割，比较时同样不计已经执行或已承诺的部分。
    active.value = quality(*old, job, settings);
    active.verified = active.value.isValid();
    return active;
}

double switchCost(const Flight &flight, const Request &job, const Settings &settings,
                  const Incumbent &active, ChannelView &view) {
    if (active.path_m.empty()) {
        return 0;
    }
    const Query query{static_cast<std::uint64_t>(std::ceil(job.switch_s * ns_per_s)),
                      static_cast<std::uint64_t>(settings.evidence_s * ns_per_s), settings.half_extent_m};
    view.switches = separated(*job.sample->view, query, active.path_m, view.curve_m);
    if (!active.isValid()) {
        return 0;
    }

    // 在共同的一个种子跨度内比较可执行趋势。位置、速度与加速度分别换算成响应时间。
    const auto &old = *job.previous;
    const double horizon_s = std::min({settings.search.edge_m / settings.cruise_m_s,
                                       old.start_s + old.ends_s.back() - job.switch_s,
                                       flight.ends_s.back()});
    constexpr int probes = 3;
    double response_s = 0;
    for (int index = 1; index <= probes; ++index) {
        const double stamp_s = job.switch_s + horizon_s * index / probes;
        const State delta = flight.evaluate(stamp_s) - old.evaluate(stamp_s);
        response_s += delta.col(Location).norm() / settings.cruise_m_s;
        response_s += delta.col(Speed).norm() / settings.max_acceleration_m_s2;
        response_s += delta.col(Acceleration).norm() / settings.max_jerk_m_s3;
    }

    // 以局部飞行时长为基准，防止全局远目标距离放大切换门槛。
    const double duration_s = old.start_s + old.ends_s.back() - job.switch_s;
    const double hysteresis_s = view.switches ? settings.switch_gain * duration_s : 0;
    return response_s / probes + hysteresis_s;
}

}  // namespace motion_planner::navigation
