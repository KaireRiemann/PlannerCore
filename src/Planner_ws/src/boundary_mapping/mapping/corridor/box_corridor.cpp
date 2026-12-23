#include <boundary_mapping/map_view.hpp>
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

} // namespace mapping::planning
