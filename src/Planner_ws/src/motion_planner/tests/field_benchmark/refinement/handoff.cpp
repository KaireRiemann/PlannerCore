#include "refinement/handoff.hpp"
#include "optimization/parameterization/guide.hpp"
#include "planning/flight.hpp"

namespace forest {
std::optional<Handoff> cut(const Problem &source, const opt::Variables &state, double elapsed_s) {
    if (!source.isValid() || !state.isValid() || !source.events.empty() || !source.integrals.empty() ||
        source.guide.durations_s.size() != state.durations_s.size() || !(elapsed_s > 0) ||
        !(elapsed_s < state.durations_s.sum())) {
        return std::nullopt;
    }

    // 以物理时间定位半开区间；恰好落在节点时使用下一段，不制造零时长。
    const auto &times = state.durations_s;
    opt::Index piece = 0;
    double local_s = elapsed_s;
    while (piece < times.size() && local_s >= times(piece)) {
        local_s -= times(piece);
        ++piece;
    }
    if (piece == times.size()) {
        return std::nullopt;
    }
    Problem::Curve curve;
    curve.generate(state.points_m, source.head, source.tail, times);
    Handoff next;
    next.problem = source;
    for (int rank = opt::Position; rank < opt::RankCount; ++rank) {
        next.problem.head.col(rank) = curve.evaluate(piece, local_s / times(piece), rank);
    }

    // 余首段过短则与后继合并，保留接管瞬间状态和总剩余时间，必须重新证明整轨。
    const double minimum_s = opt::SolveOptions{}.minimum_s;
    double first_s = times(piece) - local_s;
    if (first_s <= minimum_s) {
        ++piece;
        if (piece == times.size()) {
            return std::nullopt;
        }
        first_s += times(piece);
        next.merged_short_piece = true;
    }
    const auto count = times.size() - piece;
    next.continuation.points_m = state.points_m.bottomRows(count - 1);
    next.continuation.durations_s = times.tail(count);
    next.continuation.durations_s.head<1>().setConstant(first_s);

    // 公共参考只从原几何引导截取。能重配时则用非零端速速度包络，否则保留参考时长。
    auto &common = next.problem;
    common.corridors.erase(common.corridors.begin(), common.corridors.begin() + piece);
    common.guide.points_m = source.guide.points_m.bottomRows(count - 1);
    common.guide.durations_s = source.guide.durations_s.tail(count);
    const double fraction = nav::Settings{}.cruise_m_s / common.policy.speed_m_s;
    if (const auto seed = opt::retimePolyline(common, minimum_s, fraction)) {
        common.guide = *seed;
        next.retimed = true;
    }
    if (!next.isValid()) {
        return std::nullopt;
    }
    return next;
}

opt::Scales seamError(const Problem &problem, const opt::Variables &state) {
    Problem::Curve curve;
    curve.generate(state.points_m, problem.head, problem.tail, state.durations_s);
    opt::Scales errors{};
    for (int rank = opt::Position; rank < opt::RankCount; ++rank) {
        errors[rank] = (curve.evaluate(0, 0, rank) - problem.head.col(rank)).norm();
    }
    return errors;
}
}
