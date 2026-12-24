#pragma once

#include "optimization/solver/offline.hpp"
#include "config/offline.hpp"
#include <string>

namespace motion_planner::optimization::comparison {

constexpr int degree = BACKEND_DEGREE;
using Request = Problem<degree>;
using Curve = Request::Curve;
constexpr double minimum_s = 0.01;
constexpr double scale_m = 1.0;

/** @brief 构造带倾斜窄门的非均匀三维折线，首端有非零速度。
 * @param pieces 正段数。
 * @param amplitude_m 交替横向偏移（米）。
 * @return 固定首尾物理状态及每段半空间，可故意违反软限制。
 */
inline Request zigzag(Index pieces, double amplitude_m) {
    Request problem;
    problem.policy = replayPolicy<degree>();
    problem.head.col(Velocity) = Vector(0.3, -0.1, 0.05);
    problem.tail.col(Position) = Vector(double(pieces), 0.0, 0.0);
    problem.guide.durations_s.resize(pieces);
    problem.guide.points_m.resize(pieces - 1, Vector::RowsAtCompileTime);
    constexpr double middle_s = 0.82;
    constexpr double variation_s = 0.08;
    constexpr double gate_m = 0.32;
    const Vector tilted = Vector(0.0, 1.0, 0.3).normalized();
    for (Index piece = 0; piece < pieces; ++piece) {
        problem.guide.durations_s(piece) = middle_s + variation_s * std::sin(double(piece));
        if (piece + 1 < pieces) {
            const double sign = piece % 2 == 0 ? 1.0 : -1.0;
            problem.guide.points_m.row(piece) << piece + 1.0, sign * amplitude_m, 0.04 * sign;
        }

        // 每段在 x 方向留重叠区，交替收窄斜面约束。
        const double width_m = gate_m + 0.02 * (piece % 2);
        problem.corridors.push_back({{Vector::UnitX(), -piece - 1.4}, {-Vector::UnitX(), piece - 0.4},
                                     {tilted, -width_m}, {-tilted, -width_m},
                                     {Vector::UnitZ(), -1.0}, {-Vector::UnitZ(), -1.0}});
    }
    return problem;
}

}  // namespace motion_planner::optimization::comparison
