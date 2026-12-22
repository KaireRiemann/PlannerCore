#include "coverage.hpp"
#include <algorithm>
#include <limits>

namespace mapping::beams {
namespace {
constexpr double unit_tolerance = 1e-6;
constexpr double min_incidence_cos = 0.25;
constexpr int dimensions = 3;
constexpr int no_index = std::numeric_limits<int>::max();
/** @brief 精确相交，记下同一子面上互不覆盖的不同类型证据。
 * @param ray 已验证的世界系射线。
 * @param face 目标面。
 * @param center_m 面中心（米）。
 * @param blind_m 近场受限距离（米）。
 * @param range_m 可信评估上限（米）。
 * @param blocked 只读遮挡回调。
 * @param[in,out] out 本批次子面证据。
 */
void intersect(const Ray &ray, const Surface &face, const Vec &center_m, double blind_m, double range_m,
               const AngularIndex::Obstruction &blocked, Evidence &out) {
    const int axis = face.direction / 2;
    const int sign = face.direction % 2 ? 1 : -1;
    const double component = ray.direction[axis];
    if (sign * component < min_incidence_cos) {
        return;
    }
    const double distance_m = (center_m[axis] - ray.origin_m[axis]) / component;
    if (distance_m <= blind_m || distance_m > range_m) {
        return;
    }

    // 两个切向分量使用半开区间，一个交点只对应一个子面。
    const Vec delta = ray.origin_m + distance_m * ray.direction - center_m;
    const double first = delta[(axis + 1) % dimensions];
    const double second = delta[(axis + 2) % dimensions];
    const double half_m = face.width_m / 2;
    if (first < -half_m || first >= half_m || second < -half_m || second >= half_m) {
        return;
    }
    const unsigned bit = 1u << ((first >= 0) + 2 * (second >= 0));

    // 拒绝的方向、近场回波、已知遮挡和有效测距均不可作为空测距。
    if (ray.result == Result::Rejected || (ray.result == Result::Echo && ray.range_m <= blind_m)) {
        out.rejected_mask |= bit;
    } else if (ray.result == Result::Echo) {
        if (ray.range_m < distance_m - half_m) {
            out.blocked_mask |= bit;
        } else {
            out.echo_mask |= bit;
        }
    } else if (!((out.empty_mask & out.blocked_mask) & bit)) {
        // 同一子面的不同路径可能分别通畅和被挡，必须同时保留，避免遍历顺序影响休眠。
        if (blocked(ray.origin_m, ray.direction, distance_m)) {
            out.blocked_mask |= bit;
        } else {
            out.empty_mask |= bit;
        }
    }
}
} // namespace

bool Pose::isValid() const {
    return stamp_ns > 0 && position_m.allFinite() &&
           std::abs(rotation.squaredNorm() - 1) < unit_tolerance;
}
bool Ray::isValid() const {
    if (!origin_m.allFinite() || std::abs(direction.squaredNorm() - 1) >= unit_tolerance ||
        !direction.allFinite() || !std::isfinite(range_m) || range_m < 0) {
        return false;
    }
    if (result == Result::Echo) {
        return range_m > 0;
    }
    return result == Result::Rejected || (result == Result::NoReturn && range_m == 0);
}

std::optional<Eigen::Isometry3d> interpolate(const Pose &first, const Pose &last, uint64_t stamp_ns,
                                             const Eigen::Isometry3d &lidar_to_body) {
    if (!first.isValid() || !last.isValid() || stamp_ns < first.stamp_ns || stamp_ns > last.stamp_ns ||
        !lidar_to_body.matrix().allFinite()) {
        return std::nullopt;
    }

    // 先做无符号时间差再转浮点，避免大纪元时间损失小偏移。
    const auto interval_ns = last.stamp_ns - first.stamp_ns;
    const double fraction = interval_ns ? double(stamp_ns - first.stamp_ns) / interval_ns : 0.;
    Eigen::Isometry3d body = Eigen::Isometry3d::Identity();
    body.translation() = first.position_m + fraction * (last.position_m - first.position_m);
    body.linear() = first.rotation.slerp(fraction, last.rotation).normalized().toRotationMatrix();
    return body * lidar_to_body;
}
std::optional<Ray> project(const Eigen::Isometry3d &world_from_lidar, uint16_t theta_cdeg,
                           uint16_t phi_cdeg, uint32_t depth_mm, bool trusted) {
    constexpr int half_turn_cdeg = 18000;
    if (theta_cdeg > half_turn_cdeg || phi_cdeg > 2 * half_turn_cdeg) {
        return std::nullopt;
    }
    const double theta = theta_cdeg * pi / half_turn_cdeg;
    const double phi = phi_cdeg * pi / half_turn_cdeg;
    const Vec unit(std::sin(theta) * std::cos(phi), std::sin(theta) * std::sin(phi), std::cos(theta));
    const auto kind = depth_mm ? Result::Echo : Result::NoReturn;
    constexpr double mm_per_m = 1000;
    return Ray{world_from_lidar.translation(), world_from_lidar.linear() * unit,
               trusted ? kind : Result::Rejected, depth_mm / mm_per_m};
}
bool Evidence::isValid() const {
    return (empty_mask | blocked_mask | echo_mask | rejected_mask) <= full_mask;
}
bool Surface::isValid() const {
    return direction >= 0 && direction < 2 * dimensions && width_m > 0 && std::isfinite(width_m);
}
Vec Surface::center() const {
    Vec point = Eigen::Map<const Eigen::Vector3i>(cell.data()).cast<double>() + Vec::Constant(0.5);
    point[direction / 2] += direction % 2 ? 0.5 : -0.5;
    return point * width_m;
}
Eigen::Vector2i AngularIndex::bin(const Vec &unit) {
    const double azimuth = std::atan2(unit.y(), unit.x()) + pi;
    const double elevation = std::asin(std::clamp(unit.z(), -1., 1.)) + pi / 2;
    return {int(azimuth / bin_rad) % azimuth_bins,
            std::clamp(int(elevation / bin_rad), 0, elevation_bins - 1)};
}
AngularIndex::AngularIndex(std::vector<Ray> samples, Vec reference_m)
    : rays_(std::move(samples)), reference_(reference_m),
      heads_(azimuth_bins * elevation_bins, no_index) {
    if (!reference_.allFinite() || rays_.size() >= size_t(no_index)) {
        throw std::invalid_argument("invalid scan");
    }
    // 链式索引保留同一角度单元内的所有采样，不用单个最近深度代替。
    next_.reserve(rays_.size());
    for (const auto &ray : rays_) {
        if (!ray.isValid()) {
            throw std::invalid_argument("invalid beam");
        }
        motion_m_ = std::max(motion_m_, (ray.origin_m - reference_).norm());
        const auto key = bin(ray.direction);
        auto &head = heads_[key.x() + azimuth_bins * key.y()];
        next_.push_back(head);
        head = int(next_.size() - 1);
    }
}
Evidence AngularIndex::query(const Surface &face, double blind_m, double range_m,
                             const Obstruction &blocked) const {
    if (!face.isValid() || !(blind_m >= 0 && range_m > blind_m) || !blocked) {
        throw std::invalid_argument("invalid target");
    }
    const Vec center = face.center();
    const Vec delta = center - reference_;
    const double distance = delta.norm();
    // 面外接球加上扫描内平移。过近或背面的目标不计充分尝试。
    const double radius = face.width_m / std::sqrt(2.) + motion_m_;
    const double normal = delta[face.direction / 2] * (face.direction % 2 ? 1 : -1);
    if (distance <= radius || distance > range_m + radius || normal <= motion_m_) {
        return {};
    }

    // 球冠到方位角的保守界，跨极点时覆盖整圈，跨零度用取模。
    const double half_angle = std::asin(radius / distance);
    const double horizontal = std::hypot(delta.x(), delta.y());
    const auto key = bin(delta / distance);
    const int rows = int(std::ceil(half_angle / bin_rad)) + 1;
    int cols = azimuth_bins / 2;
    if (horizontal > radius) {
        cols = int(std::ceil(std::asin(radius / horizontal) / bin_rad)) + 1;
    }
    const int width = std::min(2 * cols + 1, azimuth_bins);

    Evidence out;
    const int last_row = std::min(elevation_bins - 1, key.y() + rows);
    for (int row = std::max(0, key.y() - rows); row <= last_row; ++row) {
        for (int offset = 0; offset < width; ++offset) {
            const auto col = (key.x() - cols + offset + azimuth_bins) % azimuth_bins;
            for (int index = heads_[row * azimuth_bins + col]; index != no_index;
                 index = next_[index]) {
                intersect(rays_[index], face, center, blind_m, range_m, blocked, out);
            }
        }
    }
    return out;
}
} // namespace mapping::beams
