#pragma once

#include "optimization/problem/problem.hpp"
#include <optional>

namespace motion_planner::optimization {

/** 空间尺度取邻段弦长的比例并受两侧走廊限制。时间坐标补偿网格长短差异。 */
struct Conditioning {
    double length_fraction = 0.2;
    // 参考网格存在短弦和贴面内点，限制各内部轴的尺度比，避免长期冻结局部形状。
    double min_length_m = 0.2;
    double max_length_m = 0.3;
    // 只有固定尺度消融指定该值，正常请求从邻接折线的各轴跨度求尺度。
    std::optional<double> fixed_exterior_m;
    double time_exponent = 0.5;
    double max_time_gain = 2.0;

    /** @brief 检查物理尺度和时间对角缩放范围。
     * @return 米制下限为正、上下界有序且指数在闭区间内时为真。
     */
    bool isValid() const {
        return std::isfinite(length_fraction) && length_fraction > 0.0 && min_length_m > 0.0
            && max_length_m >= min_length_m && std::isfinite(max_length_m)
            && (!fixed_exterior_m || (*fixed_exterior_m > 0.0 && std::isfinite(*fixed_exterior_m)))
            && time_exponent >= 0.0 && time_exponent <= 1.0
            && max_time_gain >= 1.0 && std::isfinite(max_time_gain);
    }
};

/** @brief 读取世界系引导折线上的一个结点。
 * @param problem 已验证的固定请求。
 * @param knot 从零至段数的闭区间索引。
 * @return 含首尾边界的米制位置副本。
 */
template<int Degree>
Vector guideKnot(const Problem<Degree> &problem, Index knot) {
    if (knot == 0) {
        return problem.head.col(Position);
    }
    if (knot == problem.guide.durations_s.size()) {
        return problem.tail.col(Position);
    }
    return problem.guide.points_m.row(knot - 1).transpose();
}

/** @brief 估算两侧走廊在各世界轴的最近面距离，只作预条件，不裁剪变量。
 * @param region 单位外法向的静态区域。
 * @param point 世界系引导位置（米）。
 * @param[in,out] scales 逐轴缩小的正尺度（米），可暂时到零，随后统一施加下限。
 */
inline void limitAxes(const Corridor &region, const Vector &point, Vector &scales) {
    for (const auto &plane : region) {
        const double distance_m = std::abs(plane.normal.dot(point) + plane.offset_m);
        for (Index axis = 0; axis < point.size(); ++axis) {
            const double projection = std::abs(plane.normal(axis));
            if (projection > 0.0) {
                scales(axis) = std::min(scales(axis), distance_m / projection);
            }
        }
    }
}

/** @brief 判断内点是否属于左右两段走廊的交集，避免将越界距离当作可用余量。
 * @param problem 已校验的参考请求，使用优化走廊，位置单位米。
 * @param row 从零开始的内部路点行号。
 * @return 两侧均含此点时为真，边界也算在内。
 */
template<int Degree>
bool insideOverlap(const Problem<Degree> &problem, Index row) {
    const Vector center = problem.guide.points_m.row(row).transpose();
    for (Index piece = row; piece <= row + 1; ++piece) {
        for (const auto &plane : problem.corridors[piece]) {
            if (plane.normal.dot(center) + plane.offset_m > 0.0) {
                return false;
            }
        }
    }
    return true;
}

/** @brief 根据弦长与走廊交叠区域确定每个内点的三轴尺度。
 * @param problem 已验证的世界系参考请求。
 * @param config 已验证的预条件参数。
 * @return 每行对应一个内点，各列为米制尺度，不随线搜索更新。
 */
template<int Degree>
Points spatialScales(const Problem<Degree> &problem, const Conditioning &config) {
    Points scales = problem.guide.points_m;
    for (Index row = 0; row < scales.rows(); ++row) {
        const Vector center = guideKnot(problem, row + 1);
        const Vector before = center - guideKnot(problem, row);
        const Vector after = guideKnot(problem, row + 2) - center;
        const double length_m = config.length_fraction * std::min(before.norm(), after.norm());
        Vector local = Vector::Constant(std::min(length_m, config.max_length_m));

        // 越界时没有可用净空，按相邻弦在各轴的最大投影允许回到交叠区域。
        if (!insideOverlap(problem, row)) {
            const Vector spans = before.cwiseAbs().cwiseMax(after.cwiseAbs());
            const Vector correction = spans.cwiseMax(local).cwiseMax(config.min_length_m);
            scales.row(row) = correction.transpose();
            if (config.fixed_exterior_m) {
                scales.row(row).setConstant(*config.fixed_exterior_m);
            }
            continue;
        }
        limitAxes(problem.corridors[row], center, local);
        limitAxes(problem.corridors[row + 1], center, local);
        scales.row(row) = local.cwiseMax(config.min_length_m).transpose();
    }
    return scales;
}

/** @brief 按折线累计弦长反求梯形或三角形速度曲线的段时长。
 * @param problem 已验证的参考请求，起终速度取沿首尾弦的投影，其他边界仍由样条严格满足。
 * @param speed_fraction 软速度上限的目标比例，范围 (0,1]。
 * @param minimum_s 严格正时长下界（秒）。
 * @return 独立的探索种子，越界内点、退化弦、不可达端速、短段或事件域不足返回空。必须另作硬复核。
 */
template<int Degree>
std::optional<Variables> arcSeed(const Problem<Degree> &problem, double speed_fraction, double minimum_s) {
    if (!problem.isValid() || !(speed_fraction > 0.0 && speed_fraction <= 1.0) || !(minimum_s > 0.0)) {
        return std::nullopt;
    }
    const Index pieces = problem.guide.durations_s.size();
    Eigen::VectorXd distance_m = Eigen::VectorXd::Zero(pieces + 1);
    for (Index piece = 0; piece < pieces; ++piece) {
        // 越界折线将先发生显著形变，此时弦长不是可靠的时间分配依据。
        if (piece > 0 && !insideOverlap(problem, piece - 1)) {
            return std::nullopt;
        }
        const Vector chord = guideKnot(problem, piece + 1) - guideKnot(problem, piece);
        distance_m(piece + 1) = distance_m(piece) + chord.norm();
        if (!(distance_m(piece + 1) > distance_m(piece)) || !std::isfinite(distance_m(piece + 1))) {
            return std::nullopt;
        }
    }

    // 由前后向加减速包络的交点得到可达到的峰值，短路径没有匀速平台。
    const Vector start = (guideKnot(problem, 1) - guideKnot(problem, 0)).normalized();
    const Vector end = (guideKnot(problem, pieces) - guideKnot(problem, pieces - 1)).normalized();
    const double initial = std::max(0.0, start.dot(problem.head.col(Velocity)));
    const double terminal = std::max(0.0, end.dot(problem.tail.col(Velocity)));
    const double acceleration = problem.policy.acceleration_m_s2;
    const double total_m = distance_m(pieces);
    const double peak_squared = acceleration * total_m + 0.5 * (initial * initial + terminal * terminal);
    const double cruise = std::min(speed_fraction * problem.policy.speed_m_s, std::sqrt(peak_squared));
    if (!(cruise > 0.0 && cruise >= std::max(initial, terminal))) {
        return std::nullopt;
    }
    const double rise_m = (cruise * cruise - initial * initial) / (2.0 * acceleration);
    const double fall_m = (cruise * cruise - terminal * terminal) / (2.0 * acceleration);
    const double rise_s = (cruise - initial) / acceleration;
    const double fall_s = (cruise - terminal) / acceleration;
    const double total_s = rise_s + fall_s + std::max(0.0, total_m - rise_m - fall_m) / cruise;

    // 加速段和制动段使用距离反解时间，不能把终端事件移到轨迹之外。
    Variables seed = problem.guide;
    double previous_s = 0.0;
    for (Index knot = 1; knot <= pieces; ++knot) {
        const double traveled = distance_m(knot);
        const double remaining = total_m - traveled;
        double stamp_s = rise_s + (traveled - rise_m) / cruise;
        if (traveled < rise_m) {
            stamp_s = (std::sqrt(initial * initial + 2.0 * acceleration * traveled) - initial) / acceleration;
        } else if (remaining <= fall_m) {
            stamp_s = total_s - (std::sqrt(terminal * terminal + 2.0 * acceleration * remaining) - terminal)
                / acceleration;
        }
        seed.durations_s(knot - 1) = stamp_s - previous_s;
        previous_s = stamp_s;
    }
    if (!seed.isValid() || seed.durations_s.minCoeff() <= minimum_s) {
        return std::nullopt;
    }
    for (const auto &event : problem.events) {
        if (event.elapsed_s > total_s) {
            return std::nullopt;
        }
    }
    return seed;
}

}  // namespace motion_planner::optimization
