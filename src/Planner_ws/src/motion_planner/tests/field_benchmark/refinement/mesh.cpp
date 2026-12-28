#include "refinement/mesh.hpp"

namespace forest {
namespace {
constexpr double midpoint = 0.5;

/** @brief 在能分出的段中选择同相位中点偏离弦中点最大的段。
 * @param state 当前已证曲线变量（米、秒）。
 * @param curve 对应七次最小 snap 插值器。
 * @return 合法段号，无足够长的段时为空。
 */
std::optional<opt::Index> splitIndex(const opt::Variables &state, const Problem::Curve &curve) {
    std::optional<opt::Index> selected;
    double largest_m = 0;
    for (opt::Index piece = 0; piece < state.durations_s.size(); ++piece) {
        if (midpoint * state.durations_s(piece) <= opt::SolveOptions{}.minimum_s) {
            continue;
        }
        const opt::Vector center = (curve.evaluate(piece, 0) + curve.evaluate(piece, 1)) * midpoint;
        const double error_m = (curve.evaluate(piece, midpoint) - center).norm();
        if (!selected || error_m > largest_m) {
            selected = piece;
            largest_m = error_m;
        }
    }
    return selected;
}

/** @brief 在邻段总时长不变时，选与匀速连接预测偏差最小的内部节点。
 * @param state 当前已证曲线变量（米、秒），至少两段。
 * @param curve 对应七次最小 snap 插值器。
 * @return 待合并的左侧段号。
 */
opt::Index mergeIndex(const opt::Variables &state, const Problem::Curve &curve) {
    opt::Index selected = 0;
    double smallest_m = std::numeric_limits<double>::infinity();
    for (opt::Index piece = 0; piece < state.points_m.rows(); ++piece) {
        const double phase = state.durations_s(piece) / state.durations_s.segment<2>(piece).sum();
        const opt::Vector predicted = (1 - phase) * curve.evaluate(piece, 0)
            + phase * curve.evaluate(piece + 1, 1);
        const double error_m = (predicted - curve.evaluate(piece, 1)).norm();
        if (error_m < smallest_m) {
            smallest_m = error_m;
            selected = piece;
        }
    }
    return selected;
}
}

std::optional<Problem> propose(const Problem &source, const opt::Variables &state, Edit edit) {
    if (!source.isValid() || !state.isValid() ||
        source.guide.durations_s.size() != state.durations_s.size()) {
        return std::nullopt;
    }
    Problem next = source;
    next.guide = state;
    if (edit == Edit::Preserve) {
        return next;
    }

    // 拆分采样原曲线的真中点，合并则只删除一个插值条件。两者均需重新生成并复证。
    Problem::Curve curve;
    curve.generate(state.points_m, source.head, source.tail, state.durations_s);
    auto &guide = next.guide;
    const auto pieces = state.durations_s.size();
    if (edit == Edit::Split) {
        const auto selected = splitIndex(state, curve);
        if (!selected) {
            return std::nullopt;
        }
        const auto piece = *selected;
        const auto following = pieces - piece - 1;
        guide.durations_s.resize(pieces + 1);
        guide.durations_s.head(piece) = state.durations_s.head(piece);
        guide.durations_s.segment<2>(piece).setConstant(midpoint * state.durations_s(piece));
        guide.durations_s.tail(following) = state.durations_s.tail(following);
        guide.points_m.resize(pieces, opt::Vector::RowsAtCompileTime);
        guide.points_m.topRows(piece) = state.points_m.topRows(piece);
        guide.points_m.row(piece) = curve.evaluate(piece, midpoint).transpose();
        guide.points_m.bottomRows(following) = state.points_m.bottomRows(following);
        next.corridors.push_back(source.corridors.front());
    } else if (edit == Edit::Merge && pieces > 1) {
        const auto piece = mergeIndex(state, curve);
        const auto following = pieces - piece - 2;
        guide.durations_s.resize(pieces - 1);
        guide.durations_s.head(piece) = state.durations_s.head(piece);
        guide.durations_s(piece) = state.durations_s.segment<2>(piece).sum();
        guide.durations_s.tail(following) = state.durations_s.tail(following);
        guide.points_m.resize(pieces - 2, opt::Vector::RowsAtCompileTime);
        guide.points_m.topRows(piece) = state.points_m.topRows(piece);
        guide.points_m.bottomRows(following) = state.points_m.bottomRows(following);
        next.corridors.pop_back();
    } else {
        return std::nullopt;
    }
    if (!next.isValid()) {
        return std::nullopt;
    }
    return next;
}
}
