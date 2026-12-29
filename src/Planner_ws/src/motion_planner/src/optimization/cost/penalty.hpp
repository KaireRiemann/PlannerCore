#pragma once

#include "optimization/geometry/hull.hpp"
#include <numeric>

namespace motion_planner::optimization {

struct Breakdown {
    double energy = 0.0;
    double time = 0.0;
    double knots = 0.0;
    double boundary = 0.0;
    double integral = 0.0;
    double event = 0.0;
    Scales penalties{};
    Scales peak_excess{};
    std::size_t native_skips = 0;
    std::size_t subtree_skips = 0;
    std::size_t tested_leaves = 0;
    std::size_t active = 0;

    /** @brief 汇总已加权的各域代价。
     * @return 当前标量目标，不代表硬约束通过。
     */
    double total() const {
        const double base = energy + time + knots + integral + event + boundary;
        return std::accumulate(penalties.begin(), penalties.end(), base);
    }

    /** @brief 检查累计量是否溢出。
     * @return 目标和各阶物理越限均有限时为真。
     */
    bool isValid() const {
        return std::isfinite(total()) && std::all_of(peak_excess.begin(), peak_excess.end(),
            [](double value) { return std::isfinite(value) && value >= 0.0; });
    }
};

/** @brief 计算单边平滑 L1 及其状态梯度，稠密和凸包共用残差语义。
 * @param policy 固定权重和物理限值。
 * @param rank 位置按面，其余按向量平方范数。
 * @param plane 世界系半空间，仅位置使用。
 * @param value 当前物理状态。
 * @param[in,out] report 累计加权代价和物理越限，凸包模式记录控制点越限。
 * @param[in,out] gradient 累加包含测度的状态偏导。
 * @param measure_s 时间求积权重（秒）。
 * @return 含测度的单项代价，非有限输入抛出数值异常。
 */
inline double penalize(const Policy &policy, int rank, const Plane &plane, const Vector &value,
                       Breakdown &report, Vector &gradient, double measure_s) {
    const double limit_squared = policy.limitsSquared()[rank];
    const double residual = rank == Position
        ? (plane.normal.dot(value) + plane.offset_m + policy.soft_margin_m) / policy.position_scale_m
        : value.squaredNorm() - limit_squared;
    if (!std::isfinite(residual)) {
        throw std::overflow_error("non-finite constraint");
    }
    if (residual <= 0.0 || policy.weights.penalty[rank] == 0.0) {
        return 0.0;
    }

    // 在平滑区间内同时匹配零端及线性端的函数值和一阶导数。
    const double mu = policy.smoothing;
    double loss = residual - 0.5 * mu;
    double slope = 1.0;
    if (residual < mu) {
        const double ratio = residual / mu;
        loss = (mu - 0.5 * residual) * ratio * ratio * ratio;
        slope = ratio * ratio * (3.0 - 2.0 * ratio);
    }
    const double weight = measure_s * policy.weights.penalty[rank];
    const double cost = weight * loss;
    double excess = residual * policy.position_scale_m;
    if (rank == Position) {
        gradient += (weight * slope / policy.position_scale_m) * plane.normal;
    } else {
        gradient += (2.0 * weight * slope) * value;
        excess = value.norm() - std::sqrt(limit_squared);
    }
    report.peak_excess[rank] = std::max(report.peak_excess[rank], excess);
    report.penalties[rank] += cost;
    ++report.active;
    return cost;
}

template<int Degree>
struct Workspace {
    using Curve = typename Problem<Degree>::Curve;
    Curve curve;
    typename Curve::Blocks partials;
    Eigen::VectorXd direct;
    Eigen::VectorXd prefix_seed;
    Breakdown report;

    /** @brief 清空本次评价偏导，保留曲线工作区和已有容量。
     * @param pieces 正段数。
     */
    void reset(Index pieces) {
        partials.resize(pieces);
        for (auto &block : partials) {
            block.setZero();
        }
        direct.setZero(pieces);
        prefix_seed.setZero(pieces);
        report = {};
    }

    /** @brief 检查归一化偏导缓存与时间网格的形状。
     * @return 累计代价有效且维度匹配时为真。
     */
    bool isValid() const {
        return report.isValid() && direct.size() == prefix_seed.size()
            && direct.size() == static_cast<Index>(partials.size()) && direct.allFinite();
    }
};

template<int Degree>
class HullCost {
    using Work = Workspace<Degree>;
    using Block = typename Work::Curve::Coefficients;
    NativeBounds<Degree> bounds_;
    std::vector<Operators> operators_;
    Policy policy_;
    int leaves_ = 1;

    /** @brief 对固定叶的物理控制点累加代价并转置回传。
     * @param piece 当前段。
     * @param rank 物理导数阶次。
     * @param plane 位置半空间。
     * @param values 当前节点的物理控制点，有效行数由算子决定。
     * @param matrix 归一化幂基提取算子。
     * @param scale 时长的负阶次幂。
     * @param[in,out] work 单次评价独占偏导缓存。
     */
    void leaf(Index piece, int rank, const Plane &plane, const Block &values,
              const Eigen::MatrixXd &matrix, double scale, Work &work) const {
        ++work.report.tested_leaves;
        const double duration_s = work.curve.durations()(piece);
        const double measure_s = duration_s / (leaves_ * matrix.rows());
        for (Index row = 0; row < matrix.rows(); ++row) {
            const Vector value = values.row(row).transpose();
            Vector seed = Vector::Zero();
            const double cost = penalize(policy_, rank, plane, value, work.report, seed, measure_s);
            if (seed.isZero(0.0)) {
                continue;
            }

            // h 来自积分测度，h^(-r) 来自物理导数，两项只在这里计算一次。
            work.direct(piece) += (cost - rank * seed.dot(value)) / duration_s;
            work.partials[piece].bottomRows(matrix.rows()).noalias() +=
                matrix.row(row).transpose() * (scale * seed.transpose());
        }
    }

    /** @brief 逐面或逐阶检查父节点，只有严格零贡献子树可跳过。
     * @param piece 当前段。
     * @param rank 物理导数阶次。
     * @param plane 位置半空间。
     * @param node 广度优先编号，根为零。
     * @param scale 物理导数时间尺度。
     * @param[in,out] work 当前曲线及独占偏导缓存。
     */
    void visit(Index piece, int rank, const Plane &plane, int node, double scale, Work &work) const {
        const auto &matrix = operators_[rank].tree[node];
        const auto &coefficients = work.curve.normalizedCoefficients()[piece];
        Block values;
        auto local = values.topRows(matrix.rows());
        local.noalias() = scale * matrix * coefficients.bottomRows(matrix.rows());
        if (node >= leaves_ - 1) {
            leaf(piece, rank, plane, values, matrix, scale, work);
            return;
        }

        // 父层正上界不足以证明违反，保留两个子节点的原始权重。
        const double maximum = rank == Position
            ? ((local * plane.normal).maxCoeff() + plane.offset_m + policy_.soft_margin_m)
                / policy_.position_scale_m
            : local.rowwise().squaredNorm().maxCoeff() - policy_.limitsSquared()[rank];
        if (maximum < -screen_guard) {
            ++work.report.subtree_skips;
            return;
        }
        visit(piece, rank, plane, 2 * node + 1, scale, work);
        visit(piece, rank, plane, 2 * node + 2, scale, work);
    }

    // 仅用于软目标快速筛选，近零残差回退到叶。硬验证使用独立的保守界。
    static constexpr double screen_guard = 1e-9;

    /** @brief 选择全量叶遍历或分层零项剔除。
     * @param piece 当前段。
     * @param rank 当前阶。
     * @param plane 位置半空间。
     * @param[in,out] work 当前评价工作区。
     */
    void apply(Index piece, int rank, const Plane &plane, Work &work) const {
        if (policy_.weights.penalty[rank] == 0.0) {
            return;
        }
        const double scale = std::pow(work.curve.durations()(piece), -rank);
        if (policy_.mode == Mode::FullHull) {
            for (int node = leaves_ - 1; node < 2 * leaves_ - 1; ++node) {
                visit(piece, rank, plane, node, scale, work);
            }
            return;
        }
        if (bounds_.maximum(piece, rank, plane, policy_) < -screen_guard) {
            ++work.report.native_skips;
            return;
        }
        visit(piece, rank, plane, 0, scale, work);
    }

public:
    /** @brief 固定叶拓扑，稠密模式不分配细分表。
     * @param policy 已验证的代价配置。
     */
    explicit HullCost(const Policy &policy) : policy_(policy), leaves_(1 << policy.depth) {
        if (policy.mode != Mode::Dense) {
            for (int rank = Position; rank < RankCount; ++rank) {
                operators_.emplace_back(Degree, rank, policy.depth);
            }
        }
    }

    /** @brief 对所有段的走廊和运动学约束做一次前向与局部反传。
     * @param corridors 世界系半空间集，和时长一一对应。
     * @param[in,out] work 已生成的同一条曲线及偏导缓存，禁止跨线程共享。
     */
    void accumulate(const std::vector<Corridor> &corridors, Work &work) {
        if (policy_.mode == Mode::Hierarchical) {
            bounds_.refresh(work.curve);
        }
        for (Index piece = 0; piece < work.direct.size(); ++piece) {
            for (const auto &plane : corridors[piece]) {
                apply(piece, Position, plane, work);
            }
            for (int rank = Velocity; rank < RankCount; ++rank) {
                apply(piece, rank, Plane{}, work);
            }
        }
    }
};

}  // namespace motion_planner::optimization
