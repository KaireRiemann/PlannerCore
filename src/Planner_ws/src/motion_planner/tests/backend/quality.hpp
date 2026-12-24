#pragma once

#include "cases.hpp"
#include "optimization/geometry/verify.hpp"
#include "io/offline/forest.hpp"

namespace motion_planner::optimization::comparison {

struct Quality {
    double length_m = 0.0;
    double energy = 0.0;
    double max_plane_m = -std::numeric_limits<double>::infinity();
    Scales peaks{};
    Check check = Check::Unresolved;

    /** @brief 检查复算物理量是否有限。
     * @return 有效且能量和长度非负时为真。
     */
    bool isValid() const {
        return std::isfinite(length_m) && length_m >= 0.0 && std::isfinite(energy) && energy >= 0.0
            && std::isfinite(max_plane_m) && std::all_of(peaks.begin(), peaks.end(), [](double peak) {
                return std::isfinite(peak);
            });
    }
};

/** @brief 独立构造物理导数幂系数并解析积分平方范数。
 * @param coefficients 单段归一化升幂系数。
 * @param duration_s 当前段时长（秒）。
 * @return 五次为 jerk 平方积分，七次为 snap 平方积分。
 */
inline double energy(const Curve::Coefficients &coefficients, double duration_s) {
    constexpr int rank = (degree + 1) / 2;
    Eigen::Matrix<long double, rank, 3> derivative;
    for (int row = 0; row < rank; ++row) {
        long double scale = 1.0;
        for (int order = 1; order <= rank; ++order) {
            scale *= (row + order) / duration_s;
        }
        derivative.row(row) = scale * coefficients.row(row + rank).cast<long double>();
    }
    long double integral = 0.0;
    for (int row = 0; row < rank; ++row) {
        for (int col = 0; col < rank; ++col) {
            integral += derivative.row(row).dot(derivative.row(col)) / (row + col + 1);
        }
    }
    return static_cast<double>(duration_s * integral);
}

/** @brief 用双方各自导出的实际系数独立计算密采样峰值、弧长及递归检查。
 * @param problem 同一走廊、同一硬限值。
 * @param blocks 各段升幂世界系系数。
 * @param times_s 最终物理段时长。
 * @return 质量指标，采样结果不用于证明可行。
 */
inline Quality measure(const Request &problem, const Curve::Blocks &blocks, const Decision &times_s) {
    constexpr int intervals = 1024;
    constexpr int verification_depth = 10;
    Quality quality;
    quality.check = verify(problem, blocks, times_s, verification_depth);
    for (Index piece = 0; piece < times_s.size(); ++piece) {
        const auto &block = blocks[piece];
        quality.energy += energy(block, times_s(piece));
        Vector previous = block.row(0).transpose();
        for (int step = 0; step <= intervals; ++step) {
            const double phase = double(step) / intervals;
            Jet state{Vector::Zero(), Vector::Zero(), Vector::Zero(), Vector::Zero()};
            for (int power = degree; power >= 0; --power) {
                for (int rank = Jerk; rank > Position; --rank) {
                    state[rank] = phase * state[rank] + (rank / times_s(piece)) * state[rank - 1];
                }
                state[Position] = phase * state[Position] + block.row(power).transpose();
            }

            // 两侧结点分别按所属走廊检查，负的最大面残差表示仍有余量。
            for (int rank = Velocity; rank < RankCount; ++rank) {
                quality.peaks[rank] = std::max(quality.peaks[rank], state[rank].norm());
            }
            for (const auto &plane : problem.corridors[piece]) {
                const double distance_m = plane.normal.dot(state[Position]) + plane.offset_m;
                quality.max_plane_m = std::max(quality.max_plane_m, distance_m);
            }
            quality.length_m += (state[Position] - previous).norm();
            previous = state[Position];
        }
    }
    return quality;
}

}  // namespace motion_planner::optimization::comparison
