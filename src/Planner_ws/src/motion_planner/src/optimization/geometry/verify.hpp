#pragma once

#include "optimization/geometry/hull.hpp"

namespace motion_planner::optimization {

constexpr int maximum_verification_depth = 12;

enum class Check { Clear, Violated, Unresolved };

/** @brief 独立于软罚权重对物理 PVAJ 上界作递归复核。
 * @param controls 各阶物理 Bernstein 控制点，位置单位米。
 * @param region 当前绑定的世界系半空间。
 * @param limits 各阶物理平方限值。
 * @param remaining 剩余细分层数，零表示只检查当前层。
 * @return 全部严格在界内时通过，仅以曲线上真实端点确认越限，近边界或预算不足返回未证实。
 */
inline Check inspectHull(const std::array<Points, RankCount> &controls, const Corridor &region,
                         const Scales &limits, int remaining) {
    constexpr double guard = 1e-9;
    bool uncertain = false;
    for (int rank = Position; rank < RankCount; ++rank) {
        const auto &polygon = controls[rank];
        if (!polygon.allFinite()) {
            return Check::Unresolved;
        }
        for (Index row = 0; row < polygon.rows(); ++row) {
            const Vector value = polygon.row(row).transpose();
            double maximum = value.squaredNorm() - limits[rank];
            double magnitude = 1.0 + value.squaredNorm() + limits[rank];
            if (rank == Position) {
                maximum = -std::numeric_limits<double>::infinity();
                for (const auto &plane : region) {
                    maximum = std::max(maximum, plane.normal.dot(value) + plane.offset_m);
                }
                magnitude = 1.0 + value.norm() + std::abs(maximum);
            }
            if (!std::isfinite(maximum) || !std::isfinite(magnitude)) {
                return Check::Unresolved;
            }
            if ((row == 0 || row + 1 == polygon.rows()) && maximum > guard * magnitude) {
                return Check::Violated;
            }
            uncertain = uncertain || maximum >= -guard * magnitude;
        }
    }
    if (!uncertain) {
        return Check::Clear;
    }
    if (remaining <= 0) {
        return Check::Unresolved;
    }

    // 对各阶物理控制多边形独立细分，避免对子段时间再次缩放。
    std::array<Points, RankCount> left;
    std::array<Points, RankCount> right;
    for (int rank = Position; rank < RankCount; ++rank) {
        Points scratch = controls[rank];
        left[rank].resizeLike(scratch);
        right[rank].resizeLike(scratch);
        for (Index level = 0; level < scratch.rows(); ++level) {
            const Index end = scratch.rows() - 1 - level;
            left[rank].row(level) = scratch.row(0);
            right[rank].row(end) = scratch.row(end);
            for (Index row = 0; row < end; ++row) {
                scratch.row(row) = (0.5 * (scratch.row(row) + scratch.row(row + 1))).eval();
            }
        }
    }
    const Check first = inspectHull(left, region, limits, remaining - 1);
    if (first == Check::Violated) {
        return first;
    }
    const Check second = inspectHull(right, region, limits, remaining - 1);
    return second == Check::Clear ? first : second;
}

/** @brief 复核实际系数的硬走廊和物理限值，不推断地图碰撞状态。
 * @param problem 与系数同段绑定的冻结请求。
 * @param blocks 世界系的归一化升幂系数。
 * @param times_s 每段物理时长（秒）。
 * @param depth 独立复核预算，不改变优化目标。
 * @return 任一越限优先，其次未证实，全部严格满足才通过。数值保护带不是区间算术。
 */
template<int Degree>
Check verify(const Problem<Degree> &problem, const typename Problem<Degree>::Curve::Blocks &blocks,
             const Eigen::VectorXd &times_s, int depth) {
    if (!problem.isValid() || depth < 0 || depth > maximum_verification_depth || blocks.size() != problem.corridors.size()
        || times_s.size() != static_cast<Index>(blocks.size()) || !times_s.allFinite() || times_s.minCoeff() <= 0.0) {
        return Check::Unresolved;
    }

    // 从位置控制点做前向差分，独立于代价层逐阶幂基提取路径。
    const Operators position(Degree, Position, 0);
    Check result = Check::Clear;
    for (Index piece = 0; piece < times_s.size(); ++piece) {
        std::array<Points, RankCount> controls;
        controls[Position] = position.tree.front() * blocks[piece];
        for (int rank = Velocity; rank < RankCount; ++rank) {
            const auto &previous = controls[rank - 1];
            const Index count = previous.rows() - 1;
            controls[rank] = (count / times_s(piece)) * (previous.bottomRows(count) - previous.topRows(count));
        }
        const auto status = inspectHull(controls, problem.corridors[piece], problem.policy.limitsSquared(), depth);
        if (status == Check::Violated) {
            return status;
        }
        if (status == Check::Unresolved) {
            result = status;
        }
    }
    return result;
}

}  // namespace motion_planner::optimization
