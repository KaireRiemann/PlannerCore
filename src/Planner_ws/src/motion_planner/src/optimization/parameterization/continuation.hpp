#pragma once

#include "optimization/problem/problem.hpp"
#include <optional>

namespace motion_planner::optimization {

template<int Degree>
struct Continuation {
    using Endpoint = typename Problem<Degree>::Endpoint;
    Endpoint head = Endpoint::Zero();
    Endpoint tail = Endpoint::Zero();
    Variables seed;
    Index first_piece = 0;

    /** @brief 检查截断物理种子的形状与导数。
     * @return 存在非空剩余区间且接续状态有限时为真。
     */
    bool isValid() const {
        return head.allFinite() && tail.allFinite() && seed.isValid() && first_piece >= 0;
    }
};

/** @brief 在旧轨上精确截断，保留剩余内点和两端物理导数，供新请求重新绑定。
 * @param curve 成功生成的世界系旧轨，仅读取。
 * @param elapsed_s 相对旧轨起点的秒数，结点归右段。
 * @param minimum_s 允许进入求解器的严格时长下界（秒）。
 * @return 独立物理副本，时间越界或剩余段过短时为空。不会携带旧地图或验证期限。
 */
template<int Degree>
std::optional<Continuation<Degree>> cut(const trajectory::NUBSTrajectory<3, Degree> &curve,
                                        double elapsed_s, double minimum_s) {
    if (!std::isfinite(elapsed_s) || elapsed_s < 0.0 || !std::isfinite(minimum_s) || minimum_s < 0.0) {
        return std::nullopt;
    }
    const auto &times_s = curve.durations();
    Index first = 0;
    double start_s = 0.0;
    while (first < times_s.size() && start_s + times_s(first) <= elapsed_s) {
        start_s += times_s(first);
        ++first;
    }
    if (first == times_s.size()) {
        return std::nullopt;
    }

    // 截断后仍是同次数、同内部连续阶的最小能量插值解。
    Continuation<Degree> result;
    result.first_piece = first;
    const Index pieces = times_s.size() - first;
    result.seed.durations_s = times_s.tail(pieces);
    result.seed.durations_s(0) -= elapsed_s - start_s;
    if (result.seed.durations_s.minCoeff() <= minimum_s) {
        return std::nullopt;
    }
    const double phase = (elapsed_s - start_s) / times_s(first);
    for (int rank = Position; rank < result.head.cols(); ++rank) {
        result.head.col(rank) = curve.evaluate(first, phase, rank);
        result.tail.col(rank) = curve.evaluate(times_s.size() - 1, 1.0, rank);
    }
    result.seed.points_m.resize(pieces - 1, Vector::RowsAtCompileTime);
    for (Index row = 0; row < pieces - 1; ++row) {
        result.seed.points_m.row(row) = curve.evaluate(first + row + 1, 0.0).transpose();
    }
    return result;
}

}  // namespace motion_planner::optimization
