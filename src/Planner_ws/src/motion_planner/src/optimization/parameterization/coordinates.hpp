#pragma once

#include "optimization/problem/problem.hpp"

namespace motion_planner::optimization {

using Decision = Eigen::VectorXd;
using RowPoints = Eigen::Matrix<double, Eigen::Dynamic, Vector::RowsAtCompileTime, Eigen::RowMajor>;

/** @brief 将物理量或其偏导统一排列为时长块及逐点 xyz 块。
 * @param times 逐段秒数或对应偏导。
 * @param points 逐行内点位置或对应偏导。
 * @param[out] packed 调用方独占的一维求解向量，不得与输入重叠。
 */
template<typename Matrix>
void pack(const Decision &times, const Matrix &points, Decision &packed) {
    packed.resize(times.size() + points.size());
    packed.head(times.size()) = times;
    Eigen::Map<RowPoints> target(packed.data() + times.size(), points.rows(), Vector::RowsAtCompileTime);
    target = points;
}

/** @brief 将一维物理向量还原为内点和秒数。
 * @param packed 先时长后内点的物理向量。
 * @param pieces 正段数。
 * @param[out] variables 调用方独占输出，形状错误抛参数异常。
 */
inline void unpack(const Decision &packed, Index pieces, Variables &variables) {
    constexpr int dimension = Vector::RowsAtCompileTime;
    if (pieces < 1 || packed.size() != pieces + (pieces - 1) * dimension) {
        throw std::invalid_argument("invalid physical vector");
    }
    variables.durations_s = packed.head(pieces);
    variables.points_m = Eigen::Map<const RowPoints>(packed.data() + pieces, pieces - 1, dimension);
}

/** 求解坐标和物理坐标的双向映射。参考网格在整个求解期间固定。 */
class Coordinates {
    Decision origin_;
    Index pieces_;
    double minimum_s_;
    double scale_m_;

public:
    /** @brief 以引导种子为坐标原点，采用正下界二次倒数时间映射。
     * @param guide 世界系物理引导种子。
     * @param minimum_s 严格正时长下界（秒），须小于每个参考时长。
     * @param scale_m 内点统一长度尺度（米），非法输入抛参数异常。
     */
    Coordinates(const Variables &guide, double minimum_s, double scale_m)
        : pieces_(guide.durations_s.size()), minimum_s_(minimum_s), scale_m_(scale_m) {
        if (!guide.isValid() || !(minimum_s > 0.0 && minimum_s < guide.durations_s.minCoeff())
            || !(scale_m > 0.0 && std::isfinite(scale_m))) {
            throw std::invalid_argument("invalid decision scales");
        }
        pack(guide.durations_s, guide.points_m, origin_);
    }

    /** @brief 反解独立热启动，无需修改参考目标。
     * @param seed 同拓扑的物理种子。
     * @return 无量纲求解向量，时长越界或形状不符抛参数异常。
     */
    Decision encode(const Variables &seed) const {
        if (!seed.isValid() || seed.durations_s.size() != pieces_ || seed.durations_s.minCoeff() <= minimum_s_) {
            throw std::invalid_argument("invalid physical seed");
        }
        Decision physical;
        pack(seed.durations_s, seed.points_m, physical);
        Decision decision = (physical - origin_) / scale_m_;
        for (Index piece = 0; piece < pieces_; ++piece) {
            const double ratio = (physical(piece) - minimum_s_) / (origin_(piece) - minimum_s_);
            const double magnitude = std::sqrt(2.0 * std::max(ratio, 1.0 / ratio) - 1.0) - 1.0;
            decision(piece) = ratio >= 1.0 ? magnitude : -magnitude;
        }
        return decision;
    }

    /** @brief 解码并保存对角雅可比，便于一次链式反传。
     * @param decision 无量纲求解向量。
     * @param[out] physical 物理秒数及世界系米制位置，独立存储。
     * @param[out] diagonal 对应雅可比对角，独立存储。
     * @return 形状正确、严格高于时间下界且数值有限时为真。
     */
    bool decode(const Decision &decision, Decision &physical, Decision &diagonal) const {
        if (decision.size() != origin_.size() || !decision.allFinite()) {
            return false;
        }
        physical = origin_ + scale_m_ * decision;
        diagonal.setConstant(decision.size(), scale_m_);
        for (Index piece = 0; piece < pieces_; ++piece) {
            const double tau = decision(piece);
            const double magnitude = std::abs(tau);
            const double quadratic = 1.0 + magnitude + 0.5 * magnitude * magnitude;
            const double scale_s = origin_(piece) - minimum_s_;
            const double factor = tau >= 0.0 ? quadratic : 1.0 / quadratic;
            physical(piece) = minimum_s_ + scale_s * factor;
            diagonal(piece) = scale_s * (1.0 + magnitude);
            if (tau < 0.0) {
                diagonal(piece) *= factor * factor;
            }
        }
        return physical.allFinite() && diagonal.allFinite() && physical.head(pieces_).minCoeff() > minimum_s_;
    }
};

}  // namespace motion_planner::optimization
