#pragma once

#include "optimization/cost/penalty.hpp"
#include "optimization/solver/lbfgs.hpp"

namespace motion_planner::optimization {

/** 可选的应用质量要求。使用原始物理能量，与优化器能量权重无关。 */
struct QualityGoal {
    double max_cost = 0.0;
    double max_duration_s = 0.0;
    double max_energy = 0.0;

    /** @brief 检查三项独立质量上限。
     * @return 目标有限、时长为正且物理能量上限非负有限时为真。
     */
    bool isValid() const {
        return std::isfinite(max_cost) && std::isfinite(max_duration_s) && max_duration_s > 0.0
            && std::isfinite(max_energy) && max_energy >= 0.0;
    }

    /** @brief 判断物理质量是否满足请求，仍需独立检查走廊和动力学。
     * @param cost 当前软目标。
     * @param duration_s 当前总时长（秒）。
     * @param energy 对应次数的未加权物理能量。
     * @return 三项均不超过上限时为真。
     */
    bool reached(double cost, double duration_s, double energy) const {
        return cost <= max_cost && duration_s <= max_duration_s && energy <= max_energy;
    }
};

struct Stability {
    int window = 5;
    int minimum_iterations = 10;
    int consecutive = 2;
    double relative_cost = 1e-3;
    double relative_duration = 0.02;
    double displacement_m = 0.01;
    double relative_violation = 0.005;

    /** @brief 检查多步停止窗口和独立物理门槛。
     * @return 至少比较两个接受步，所有上限为正且有限时为真。
     */
    bool isValid() const {
        const auto positive = [](double bound) {
            return std::isfinite(bound) && bound > 0.0;
        };
        return window >= 2 && minimum_iterations >= window && consecutive >= 1
            && positive(relative_cost) && positive(relative_duration)
            && positive(displacement_m) && positive(relative_violation);
    }
};

/** 每次求解独占一个窗口，任何试探拒绝均不更新历史。 */
class StabilityWindow {
    Stability config_;
    std::deque<double> costs_;
    Variables previous_;
    Scales excess_{};
    int streak_ = 0;

public:
    /** @brief 固定已校验的物理稳定判据。
     * @param config 正窗口、连续命中次数和物理变化上限。
     */
    explicit StabilityWindow(const Stability &config) : config_(config) {}

    /** @brief 累计目标窗口和相邻物理步长，只有连续通过复核的候选可快停。
     * @param step 当前被接受的求解记录。
     * @param state 世界系内点（米）及各段秒数。
     * @param report 当前位置距离与各阶物理导数超限。
     * @param limits 硬约束的物理尺度。
     * @param clear 当前候选是否已独立复核通过。
     * @return 目标、步长和各阶残差变化连续稳定且可行时为真。
     */
    bool append(const Solution &step, const Variables &state, const Breakdown &report,
                const Policy &limits, bool clear) {
        costs_.push_back(step.cost);
        bool stable = false;
        if (static_cast<int>(costs_.size()) > config_.window) {
            const double reference = std::max(1.0, std::abs(step.cost));
            const double relative = std::abs(costs_.front() - step.cost) / reference;
            costs_.pop_front();
            stable = clear && step.iterations >= config_.minimum_iterations
                && relative <= config_.relative_cost && smallStep(state, report, limits);
        }
        previous_ = state;
        excess_ = report.peak_excess;
        streak_ = stable ? streak_ + 1 : 0;
        return streak_ >= config_.consecutive;
    }

private:
    /** @brief 比较物理变化，避免参考原点或求解坐标尺度影响停止条件。
     * @param state 当前物理点。
     * @param report 当前软违反量。
     * @param limits 各阶物理归一尺度。
     * @return 每段相对时间、内点位移和残差变化均足够小时为真。
     */
    bool smallStep(const Variables &state, const Breakdown &report, const Policy &limits) const {
        const auto relative = (state.durations_s - previous_.durations_s).array().abs()
            / previous_.durations_s.array();
        if (state.boundary.size() && (state.boundary - previous_.boundary).cwiseAbs().maxCoeff()
            > config_.relative_duration) {
            return false;
        }
        if (relative.maxCoeff() > config_.relative_duration) {
            return false;
        }
        if (state.points_m.rows() > 0
            && (state.points_m - previous_.points_m).rowwise().norm().maxCoeff() > config_.displacement_m) {
            return false;
        }
        const Scales scales{limits.position_scale_m, limits.speed_m_s, limits.acceleration_m_s2, limits.jerk_m_s3};
        for (int rank = Position; rank < RankCount; ++rank) {
            const double change = std::abs(report.peak_excess[rank] - excess_[rank]);
            if (change > config_.relative_violation * scales[rank]) {
                return false;
            }
        }
        return true;
    }
};

}  // namespace motion_planner::optimization
