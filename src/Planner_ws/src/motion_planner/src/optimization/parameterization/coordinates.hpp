#pragma once

#include "optimization/parameterization/initialization.hpp"

namespace motion_planner::optimization {

using Decision = Eigen::VectorXd;
using RowPoints = Eigen::Matrix<double, Eigen::Dynamic, Vector::RowsAtCompileTime, Eigen::RowMajor>;

/** @brief 将物理量或其偏导统一排列为时长块及逐点 xyz 块。
 * @param times 逐段秒数或对应偏导。
 * @param points 逐行内点位置或对应偏导。
 * @param[out] packed 调用方独占的一维求解向量，不得与输入重叠。
 * @param extra 无量纲边界坐标或其完整梯度，默认空。
 */
template<typename Matrix>
void pack(const Decision &times, const Matrix &points, Decision &packed, const Decision &extra = {}) {
    packed.resize(times.size() + points.size() + extra.size());
    packed.tail(extra.size()) = extra;
    packed.head(times.size()) = times;
    Eigen::Map<RowPoints> target(packed.data() + times.size(), points.rows(), Vector::RowsAtCompileTime);
    target = points;
}

/** @brief 将一维物理向量还原为内点和秒数。
 * @param packed 先时长后内点的物理向量。
 * @param pieces 正段数。
 * @param[out] variables 调用方独占输出，形状错误抛参数异常。
 * @param extra 本次请求的固定边界变量数。
 */
inline void unpack(const Decision &packed, Index pieces, Variables &variables, Index extra = 0) {
    constexpr int dimension = Vector::RowsAtCompileTime;
    if (pieces < 1 || extra < 0 || packed.size() != pieces + (pieces - 1) * dimension + extra) {
        throw std::invalid_argument("invalid physical vector");
    }
    variables.boundary = packed.tail(extra);
    variables.durations_s = packed.head(pieces);
    variables.points_m = Eigen::Map<const RowPoints>(packed.data() + pieces, pieces - 1, dimension);
}

/** 求解坐标和物理坐标的双向映射。参考网格在整个求解期间固定。 */
class Coordinates {
    Decision origin_;
    Index pieces_;
    Index extra_;
    double minimum_s_;
    Decision scales_;

public:
    /** @brief 以引导种子为坐标原点，采用正下界二次倒数时间映射。
     * @param guide 世界系物理引导种子。
     * @param minimum_s 严格正时长下界（秒），须小于每个参考时长。
     * @param scale_m 内点统一长度尺度（米），非法输入抛参数异常。
     */
    Coordinates(const Variables &guide, double minimum_s, double scale_m)
        : pieces_(guide.durations_s.size()), extra_(guide.boundary.size()), minimum_s_(minimum_s) {
        if (!guide.isValid() || !(minimum_s > 0.0 && minimum_s < guide.durations_s.minCoeff())
            || !(scale_m > 0.0 && std::isfinite(scale_m))) {
            throw std::invalid_argument("invalid decision scales");
        }
        pack(guide.durations_s, guide.points_m, origin_, guide.boundary);
        scales_.setConstant(origin_.size(), scale_m);
        scales_.head(pieces_).setOnes();
        scales_.tail(extra_).setOnes();
    }

    /** @brief 固定物理参考网格，按相邻弦长和各轴面距缩放空间，按段长比例缩放时间坐标。
     * @param problem 世界系参考请求，非法配置抛参数异常。
     * @param minimum_s 物理段时长严格下界（秒）。
     * @param config 冻结的对角预条件参数。
     */
    template<int Degree>
    Coordinates(const Problem<Degree> &problem, double minimum_s, const Conditioning &config)
        : Coordinates(problem.guide, minimum_s, config.max_length_m) {
        if (!config.isValid() || !problem.isValid()) {
            throw std::invalid_argument("invalid conditioning");
        }

        // 将时间雅可比从正比于时长平滑过渡到常量，并限制极端网格的放大倍数。
        const auto &times_s = problem.guide.durations_s;
        const double mean_s = times_s.mean() - minimum_s;
        Decision gains(pieces_);
        for (Index piece = 0; piece < pieces_; ++piece) {
            const double ratio = mean_s / (times_s(piece) - minimum_s);
            const double gain = std::pow(ratio, config.time_exponent);
            gains(piece) = std::clamp(gain, 1.0 / config.max_time_gain, config.max_time_gain);
        }
        pack(gains, spatialScales(problem, config), scales_, Decision::Ones(extra_));
    }

    /** @brief 反解独立热启动，无需修改参考目标。
     * @param seed 同拓扑的物理种子。
     * @return 无量纲求解向量，时长越界或形状不符抛参数异常。
     */
    Decision encode(const Variables &seed) const {
        if (!seed.isValid() || seed.boundary.size() != extra_ || seed.durations_s.size() != pieces_ || seed.durations_s.minCoeff() <= minimum_s_) {
            throw std::invalid_argument("invalid physical seed");
        }
        Decision physical;
        pack(seed.durations_s, seed.points_m, physical, seed.boundary);
        Decision decision = (physical - origin_).cwiseQuotient(scales_);
        for (Index piece = 0; piece < pieces_; ++piece) {
            const double ratio = (physical(piece) - minimum_s_) / (origin_(piece) - minimum_s_);
            const double magnitude = std::sqrt(2.0 * std::max(ratio, 1.0 / ratio) - 1.0) - 1.0;
            const double tau = ratio >= 1.0 ? magnitude : -magnitude;
            decision(piece) = tau / scales_(piece);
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
        physical = origin_ + scales_.cwiseProduct(decision);
        diagonal = scales_;
        for (Index piece = 0; piece < pieces_; ++piece) {
            const double tau = decision(piece) * scales_(piece);
            const double magnitude = std::abs(tau);
            const double quadratic = 1.0 + magnitude + 0.5 * magnitude * magnitude;
            const double scale_s = origin_(piece) - minimum_s_;
            const double factor = tau >= 0.0 ? quadratic : 1.0 / quadratic;
            physical(piece) = minimum_s_ + scale_s * factor;
            diagonal(piece) = scales_(piece) * scale_s * (1.0 + magnitude);
            if (tau < 0.0) {
                diagonal(piece) *= factor * factor;
            }
        }
        return physical.allFinite() && diagonal.allFinite() && physical.head(pieces_).minCoeff() > minimum_s_;
    }
};

}  // namespace motion_planner::optimization
