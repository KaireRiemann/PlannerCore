#pragma once

#include "cases.hpp"
#include "optimization/geometry/verify.hpp"
#include "optimization/parameterization/continuation.hpp"

namespace motion_planner::optimization::comparison {

/** @brief 验证旧轨段内截断、结点归属、极短余段和再次插值的一致性。
 * @return 接续物理导数、剩余轨迹和边界拒绝逻辑均成立时为真。
 */
inline bool checkContinuation() {
    auto problem = zigzag(5, 0.18);
    Curve old;
    old.generate(problem.guide.points_m, problem.head, problem.tail, problem.guide.durations_s);
    constexpr Index first = 1;
    constexpr double split = 0.38;
    const double start_s = old.durations()(0);
    const double switch_s = start_s + split * old.durations()(first);
    const auto remaining = cut(old, switch_s, minimum_s);
    const auto knot = cut(old, start_s, minimum_s);
    if (!remaining || !remaining->isValid() || !knot || knot->first_piece != first
        || cut(old, start_s - 0.5 * minimum_s, minimum_s) || cut(old, -1.0, minimum_s)) {
        return false;
    }

    // 新窗口首段重新归一化，其余各段相位保持不变。
    Curve replay;
    replay.generate(remaining->seed.points_m, remaining->head, remaining->tail, remaining->seed.durations_s);
    constexpr double tolerance = 1e-8;
    for (Index piece = 0; piece < replay.durations().size(); ++piece) {
        for (double phase : {0.0, 0.35, 1.0}) {
            const double original = piece == 0 ? split + (1.0 - split) * phase : phase;
            for (int rank = Position; rank < RankCount; ++rank) {
                const Vector reference = old.evaluate(piece + first, original, rank);
                if ((reference - replay.evaluate(piece, phase, rank)).norm() > tolerance) {
                    return false;
                }
            }
        }
    }
    return true;
}

/** @brief 用抛物线检验父层保守性、采样间越限以及禁用罚权后的独立硬检查。
 * @return 零预算未证实、细分可行、区间中点违规均被正确区分时为真。
 */
inline bool checkWitnesses() {
    auto problem = zigzag(1, 0.0);
    problem.policy.weights.penalty.fill(0.0);
    constexpr double safe_height_m = 1.05;
    problem.corridors.front() = {{Vector::UnitY(), -safe_height_m}};
    Curve::Blocks blocks(1);
    auto &block = blocks.front();
    block.setZero();
    constexpr int linear = 1;
    constexpr int quadratic = 2;
    constexpr int vertical = 1;
    constexpr double curvature_m = 4.0;
    block(linear, vertical) = curvature_m;
    block(quadratic, vertical) = -curvature_m;
    const Decision times_s = Decision::Constant(1, 3.0);
    if (verify(problem, blocks, times_s, 0) != Check::Unresolved
        || verify(problem, blocks, times_s, 1) != Check::Clear) {
        return false;
    }

    // 端点均为零，峰值一米只能在区间内部见证。
    constexpr double low_height_m = 0.95;
    problem.corridors.front().front().offset_m = -low_height_m;
    if (verify(problem, blocks, times_s, 1) != Check::Violated) {
        return false;
    }
    problem.corridors.front().front().offset_m = -1.0;
    return verify(problem, blocks, times_s, 4) == Check::Unresolved;
}

}  // namespace motion_planner::optimization::comparison
