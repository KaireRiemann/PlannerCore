#include "assessment.hpp"
#include <algorithm>

namespace mapping::beams {
namespace {
constexpr int X = 0, Y = 1, Z = 2;
constexpr int directions = 6;

/** @brief 将 Eigen 世界坐标转换为现有 DDA 的点类型。
 * @param value 三维米制量或单位方向。
 * @return 逐轴等值副本。
 */
Point point(const Vec &value) {
    return {value.x(), value.y(), value.z()};
}
} // namespace

Index Key::target(int steps) const {
    auto result = cell;
    result[direction / 2] += direction % 2 ? steps : -steps;
    return result;
}

size_t Snapshot::slot(Index cell) const {
    const size_t nx = box_.hi[X] - box_.lo[X];
    const size_t ny = box_.hi[Y] - box_.lo[Y];
    return cell[X] - box_.lo[X] + nx * (cell[Y] - box_.lo[Y] + ny * (cell[Z] - box_.lo[Z]));
}
Snapshot::Snapshot(Box window, double width_m, const std::vector<Span> &known,
                   const std::vector<Index> &risks)
    : box_(window), width_m_(width_m) {
    checkBox(window);
    if (!std::isfinite(width_m) || width_m <= 0) {
        throw std::invalid_argument("invalid grid");
    }
    // 和局部地图使用相同的最大块预算，拒绝尺寸溢出。
    constexpr size_t max_cells = 4096ull * N * N * N;
    size_t count = 1;
    for (int axis = 0; axis < 3; ++axis) {
        const size_t length = window.hi[axis] - window.lo[axis];
        if (count > max_cells / length) {
            throw std::invalid_argument("snapshot too large");
        }
        count *= length;
    }
    cells_.resize(count, State::Unknown);
    risks_.resize(count);
    for (const auto &run : known) {
        if (!inside(window, run.begin) || run.end_z > window.hi[Z]) {
            throw std::invalid_argument("outside span");
        }
        for (auto cell = run.begin; cell[Z] < run.end_z; ++cell[Z]) {
            cells_[slot(cell)] = run.value;
        }
    }
    for (const auto &cell : risks) {
        if (inside(window, cell)) {
            risks_[slot(cell)] = true;
        }
    }

    // 在压缩列展开后的只读切片上提取六向面。窗外不属于本次评价域。
    for (const auto &run : known) {
        if (run.value != State::Free) {
            continue;
        }
        for (auto cell = run.begin; cell[Z] < run.end_z; ++cell[Z]) {
            for (int direction = 0; direction < directions; ++direction) {
                Key face{cell, direction};
                if (at(face.target()) == State::Unknown) {
                    faces_.push_back(face);
                }
            }
        }
    }
    std::sort(faces_.begin(), faces_.end());
}

std::optional<State> Snapshot::at(Index cell) const {
    if (!inside(box_, cell)) {
        return std::nullopt;
    }
    return cells_[slot(cell)];
}
bool Snapshot::obstructed(const Vec &origin_m, const Vec &unit, double distance_m,
                          double blind_m) const {
    const auto origin = point(origin_m);
    if (!inside(box_, quantize(origin, width_m_))) {
        return true;
    }
    bool blocked = false;
    // 在面前结束，不让浮点误差把目标侧未知格算成前置遮挡。
    const double epsilon_m = width_m_ * 1e-8;
    walkSegment(box_, width_m_, origin, point(unit), blind_m, distance_m - epsilon_m, nullptr,
                [&](Index cell, double) {
                    const auto index = slot(cell);
                    blocked |= cells_[index] != State::Free || risks_[index];
                });
    return blocked;
}

bool Policy::isValid() const {
    return blind_m >= 0 && range_m > blind_m && std::isfinite(range_m) && angle_deg > 0 &&
           angle_deg < 180 && baseline_m > 0 && std::isfinite(baseline_m) && required_views >= 2 &&
           required_views <= view_slots && per_view_coverage > 0 && per_view_coverage <= 1 &&
           min_coverage > 0 && min_coverage <= 1 && max_gain >= 0 && max_gain < 1 && depth_cells > 0 &&
           depth_cells <= N && capacity > 0 && (!domain || valid(*domain));
}
bool Rating::isValid() const {
    return face.direction >= 0 && face.direction < directions && views <= view_slots &&
           multi_coverage >= 0 && multi_coverage <= 1 && gain >= 0 && gain <= 1 && evidence.isValid();
}
Evaluator::Evaluator(Policy policy) : policy_(policy) {
    if (!policy_.isValid()) {
        throw std::invalid_argument("invalid frontier policy");
    }
}

bool Evaluator::addView(Track &track, unsigned mask, const Vec &center_m, const Vec &origin_m) const {
    const Vec direction = (center_m - origin_m).normalized();
    const double limit = std::cos(policy_.angle_deg * radians);

    // 近似相同视点只合并掩码。重复照射不触发写盘。
    bool independent = true;
    for (auto &view : track.views) {
        const Vec baseline = origin_m - view.origin_m;
        const double transverse = baseline.cross(direction).norm();
        const double alignment = (center_m - view.origin_m).normalized().dot(direction);
        if (alignment > limit || transverse < policy_.baseline_m) {
            independent = false;
        }
        if (baseline.norm() < policy_.baseline_m / 2 && alignment > limit) {
            const unsigned previous = view.mask;
            view.mask |= mask;
            return previous != view.mask;
        }
    }
    if (!independent) {
        return false;
    }
    if (track.views.size() < view_slots) {
        track.views.push_back({origin_m, mask});
        return true;
    }

    // 满槽时只用更完整的独立观测替换，不能拼接两处视点的掩码。
    auto weakest = std::min_element(
        track.views.begin(), track.views.end(), [](const View &left, const View &right) {
            return __builtin_popcount(left.mask) < __builtin_popcount(right.mask);
        });
    if (__builtin_popcount(weakest->mask) >= __builtin_popcount(mask)) {
        return false;
    }
    *weakest = {origin_m, mask};
    return true;
}

bool Evaluator::accumulate(Rating &rating, Track &track, const Vec &center_m,
                           const Vec &origin_m) const {
    // 真实进展与风险撤销休眠。空证据不会重置已从磁盘恢复的记录。
    const auto &observation = rating.evidence;
    if (observation.echo_mask || observation.blocked_mask || observation.rejected_mask ||
        rating.gain > policy_.max_gain) {
        const bool existed = !track.views.empty();
        track = {};
        if (observation.blocked_mask || observation.rejected_mask) {
            rating.status = Status::ChangeView;
        }
        return existed;
    }
    const bool updated =
        observation.empty_mask && addView(track, observation.empty_mask, center_m, origin_m);

    // 每个子面独立计数，禁止不同视点各扫一角后误判整面已充分尝试。
    std::array<unsigned, subfaces> support{};
    for (const auto &view : track.views) {
        if (__builtin_popcount(view.mask) >= policy_.per_view_coverage * subfaces) {
            ++rating.views;
        }
        for (int part = 0; part < subfaces; ++part) {
            support[part] += bool(view.mask & (1u << part));
        }
    }
    const auto repeated =
        std::count_if(support.begin(), support.end(), [](unsigned count) { return count >= 2; });
    rating.multi_coverage = double(repeated) / subfaces;
    const bool dormant =
        rating.views >= policy_.required_views && rating.multi_coverage >= policy_.min_coverage;
    if (dormant) {
        rating.status = Status::Dormant;
    }
    const bool changed = updated || dormant != track.dormant;
    track.dormant = dormant;
    return changed;
}

std::vector<Rating> Evaluator::measure(const Snapshot &before, const Snapshot &after,
                                       const AngularIndex &scan) const {
    if (before.resolution() != after.resolution()) {
        throw std::invalid_argument("grid changed");
    }
    std::vector<Rating> results;
    results.reserve(after.faces().size());
    const auto blocked = [&](const Vec &origin, const Vec &direction, double distance) {
        return after.obstructed(origin, direction, distance, policy_.blind_m);
    };
    // 使用上一版本中仍在窗口内的固定短柱，逐格核对 Unknown 到已知的变化。
    for (const auto &face : before.faces()) {
        const auto current = after.at(face.cell);
        const auto neighbor = after.at(face.target());
        if (!current || !neighbor) {
            continue;
        }
        Rating rating;
        rating.face = face;
        int unknown = 0;
        int changed = 0;
        for (int depth = 1; depth <= policy_.depth_cells; ++depth) {
            const auto target = face.target(depth);
            if (before.at(target) != State::Unknown || !after.at(target)) {
                break;
            }
            if (policy_.domain && !inside(*policy_.domain, target)) {
                break;
            }
            ++unknown;
            changed += after.at(target) != State::Unknown;
        }
        if (unknown) {
            rating.gain = double(changed) / unknown;
        }
        if (*current != State::Free || *neighbor != State::Unknown) {
            rating.status = Status::Resolved;
        } else if (policy_.domain &&
                   (!inside(*policy_.domain, face.cell) || !inside(*policy_.domain, face.target()))) {
            rating.status = Status::Outside;
        } else {
            const Surface surface{face.cell, face.direction, after.resolution()};
            rating.evidence = scan.query(surface, policy_.blind_m, policy_.range_m, blocked);
            if (after.hasRisk(face)) {
                rating.evidence.rejected_mask = full_mask;
            }
        }
        results.push_back(rating);
    }

    // 新生成面不继承相邻面的记录。滑入旧面也要先检查本次遮挡和命中。
    for (const auto &face : after.faces()) {
        if (std::binary_search(before.faces().begin(), before.faces().end(), face)) {
            continue;
        }
        Rating fresh;
        fresh.face = face;
        if (policy_.domain &&
            (!inside(*policy_.domain, face.cell) || !inside(*policy_.domain, face.target()))) {
            fresh.status = Status::Outside;
        } else if (!before.at(face.cell) || !before.at(face.target())) {
            const Surface surface{face.cell, face.direction, after.resolution()};
            fresh.evidence = scan.query(surface, policy_.blind_m, policy_.range_m, blocked);
            if (after.hasRisk(face)) {
                fresh.evidence.rejected_mask = full_mask;
            }
        }
        results.push_back(fresh);
    }
    return results;
}
} // namespace mapping::beams
