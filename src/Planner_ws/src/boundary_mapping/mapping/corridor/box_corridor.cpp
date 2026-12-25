#include <boundary_mapping/map_view.hpp>
#include <cmath>
#include <cmath>

namespace mapping::planning {

std::optional<std::vector<Box>> MapView::corridor(const std::vector<Position> &guide_m,
                                                   double padding_m, const Query &query) const {
    if (guide_m.size() < 2 || !std::isfinite(padding_m) || padding_m <= 0 ||
        !guide_m.front().allFinite()) {
        return std::nullopt;
    }

    // 每对相邻盒均包含以公共端点为中心的余量盒，失败时不提交半条走廊。
    const Position margin = Position::Constant(padding_m);
    std::vector<Box> boxes;
    boxes.reserve(guide_m.size() - 1);
    for (std::size_t index = 1; index < guide_m.size(); ++index) {
        const auto &start = guide_m[index - 1];
        const auto &end = guide_m[index];
        if (!end.allFinite()) {
            return std::nullopt;
        }
        const Box box{start.cwiseMin(end) - margin, start.cwiseMax(end) + margin};
        if (checkRegion(box, query) != Verdict::Clear) {
            return std::nullopt;
        }
        boxes.push_back(box);
    }
    return boxes;
}

std::optional<Box> MapView::inflateSeed(const Position &start_m, const Position &end_m,
                                        double expansion_m, const Query &query) const {
    if (!start_m.allFinite() || !end_m.allFinite() || !std::isfinite(expansion_m) || expansion_m < 0.0) {
        return std::nullopt;
    }
    Box region{start_m.cwiseMin(end_m), start_m.cwiseMax(end_m)};
    if (checkRegion(region, query) != Verdict::Clear) {
        return std::nullopt;
    }

    // 沿每个面单调二分到格宽的 1/32，始终只保留已验证的整盒。
    constexpr double subdivisions = 32.0;
    for (Eigen::Index axis = 0; axis < start_m.size(); ++axis) {
        for (const double sign : {-1.0, 1.0}) {
            const Box seed = region;
            double lower_m = 0.0;
            double upper_m = expansion_m;
            double step_m = expansion_m;
            do {
                Box trial = seed;
                auto &face = sign > 0 ? trial.upper_m : trial.lower_m;
                face(axis) += sign * step_m;
                if (checkRegion(trial, query) == Verdict::Clear) {
                    region = trial;
                    lower_m = step_m;
                } else {
                    upper_m = step_m;
                }
                step_m = lower_m + (upper_m - lower_m) / 2.0;
            } while (upper_m - lower_m > resolution_m_ / subdivisions &&
                     step_m > lower_m && step_m < upper_m);
        }
    }
    return region;
}

} // namespace mapping::planning
