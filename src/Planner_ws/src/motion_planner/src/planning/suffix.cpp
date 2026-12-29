#include "planning/continuation.hpp"
#include <algorithm>

namespace motion_planner::navigation {
namespace {

/** @brief 对归一化幂基执行仿射代换 u = phase + (1-phase)v，保留物理导数。
 * @param source 原段升幂系数，世界米。
 * @param phase 起点相位，范围 [0,1)。
 * @return 从新起点至原段末的归一化系数。
 */
Flight::Polynomial restrictRight(const Flight::Polynomial &source, double phase) {
    Flight::Polynomial result = Flight::Polynomial::Zero();
    result.row(0) = source.row(degree);
    // 从高次向低次做 Horner 复合，降序更新使乘法读到上一轮系数。
    for (int power = degree - 1; power >= 0; --power) {
        for (int row = degree - power; row > 0; --row) {
            const Eigen::RowVector3d next = phase * result.row(row) + (1 - phase) * result.row(row - 1);
            result.row(row) = next;
        }
        result.row(0) = phase * result.row(0) + source.row(power);
    }
    return result;
}
}  // namespace

std::optional<Flight> freezePrefix(const Request &job, const Settings &settings, Branch &tail) {
    auto &prefix = tail.prefix;
    if (!job.previous || job.reuse_until_s || job.refine_final || !tail.isValid() ||
        prefix.durations_s.empty() || job.previous->braking || job.previous->generation != job.generation) {
        return std::nullopt;
    }
    const auto &old = *job.previous;
    const double offset_s = job.switch_s - old.start_s;
    const auto start = std::upper_bound(old.ends_s.begin(), old.ends_s.end(), offset_s);
    if (offset_s < 0 || start == old.ends_s.end()) {
        return std::nullopt;
    }

    // 只有逐段对应原结点的连续前缀可锁定，跨段合并、剪枝和截断点仍用热启动。
    const std::size_t first = start - old.ends_s.begin();
    Flight fixed;
    fixed.generation = job.generation;
    fixed.start_s = job.switch_s;
    fixed.route.guide_m.push_back(job.head.col(Location));
    const double room_m = settings.search.edge_m +
        settings.cruise_m_s * settings.cruise_m_s / (2 * settings.max_acceleration_m_s2);
    for (std::size_t index = 0; index < prefix.durations_s.size(); ++index) {
        const auto piece = first + index;
        if (piece >= old.ends_s.size() ||
            !std::binary_search(prefix.retained_indices.begin(), prefix.retained_indices.end(), index)) {
            break;
        }
        const auto state = old.evaluateOffset(old.ends_s[piece]);
        const auto &point = prefix.points_m[index + 1];
        const double tolerance_m = settings.max_speed_m_s * std::numeric_limits<double>::epsilon() * job.switch_s;
        if ((state.col(Location) - point).norm() > tolerance_m ||
            (tail.route.guide_m.back() - point).norm() < room_m) {
            break;
        }

        // 方向大幅改变时将转向空间留给自由后缀，不把冲向障碍的前缀固化。
        const Position outgoing = tail.route.guide_m[index + 2] - point;
        if (outgoing.dot(state.col(Speed)) <= 0) {
            break;
        }
        fixed.route.guide_m.push_back(state.col(Location));
        fixed.route.regions.push_back(prefix.regions[index]);
        fixed.coefficients.push_back(old.coefficients[piece]);
        fixed.polygons.push_back(old.polygons[piece]);
        fixed.ends_s.push_back(old.ends_s[piece] - offset_s);
    }
    const std::size_t count = fixed.ends_s.size();
    if (!count) {
        return std::nullopt;
    }

    // 仅第一段需要切片，其余段逐字保留。控制多边形和执行多项式用同一相位。
    const double begin_s = first ? old.ends_s[first - 1] : 0;
    const double phase = (offset_s - begin_s) / (old.ends_s[first] - begin_s);
    fixed.coefficients.front() = restrictRight(old.coefficients[first], phase);
    fixed.polygons.front() = rightPolygon(old.polygons[first], phase);
    fixed.route.raw_m = fixed.route.guide_m;
    if (!fixed.isValid()) {
        return std::nullopt;
    }

    // 解除冻结段以后的时长约束，重新按实际出口速度给曲线分时。
    auto &route = tail.route;
    route.guide_m.erase(route.guide_m.begin(), route.guide_m.begin() + count);
    route.guide_m.front() = fixed.route.guide_m.back();
    route.regions.erase(route.regions.begin(), route.regions.begin() + count);
    route.raw_m = route.guide_m;
    prefix = {};
    prefix.points_m.push_back(route.guide_m.front());
    return fixed;
}

bool prepend(const Flight &prefix, Flight &tail) {
    constexpr double tolerance = 1e-7;
    const State seam = prefix.evaluateOffset(prefix.ends_s.back()) - tail.evaluateOffset(0);
    if (!seam.allFinite() || seam.cwiseAbs().maxCoeff() > tolerance) {
        return false;
    }
    for (auto &end_s : tail.ends_s) {
        end_s += prefix.ends_s.back();
    }
    tail.ends_s.insert(tail.ends_s.begin(), prefix.ends_s.begin(), prefix.ends_s.end());
    tail.coefficients.insert(tail.coefficients.begin(), prefix.coefficients.begin(), prefix.coefficients.end());
    tail.polygons.insert(tail.polygons.begin(), prefix.polygons.begin(), prefix.polygons.end());

    // 公共接点仅保存一次，整轨的接管时刻与父序号不变。
    auto &route = tail.route;
    route.regions.insert(route.regions.begin(), prefix.route.regions.begin(), prefix.route.regions.end());
    route.guide_m.insert(route.guide_m.begin(), prefix.route.guide_m.begin(), prefix.route.guide_m.end() - 1);
    route.raw_m = route.guide_m;
    tail.reused_edges = static_cast<int>(prefix.ends_s.size());
    tail.reused_boxes = tail.reused_edges;
    return tail.isValid();
}

}  // namespace motion_planner::navigation
