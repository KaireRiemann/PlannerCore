#pragma once

#include "optimization/cost/penalty.hpp"

namespace motion_planner::optimization {

/** 持有一次请求的副本和独占缓存。不同求解实例可并行，回调须满足相同条件。 */
template<int Degree>
class Objective {
    using Request = Problem<Degree>;
    using Curve = typename Request::Curve;
    using Gradient = typename Curve::Gradient;
    Request problem_;
    Workspace<Degree> work_;
    HullCost<Degree> hull_;
    Gradient energy_gradient_;
    Eigen::VectorXd extra_;

    /** @brief 在初始化算子前校验冻结请求。
     * @param problem 按值接收的离线问题。
     * @return 校验后的独立副本，非法输入抛参数异常。
     */
    static Request checked(Request problem) {
        if (!problem.isValid()) {
            throw std::invalid_argument("invalid offline problem");
        }
        return problem;
    }

    /** @brief 生成当前世界系 PVAJ 样本。
     * @param piece 所在段。
     * @param phase 归一化段内相位。
     * @param elapsed_s 切换以来的秒数。
     * @return 不借用曲线内部存储的样本。
     */
    Sample sample(Index piece, double phase, double elapsed_s) const {
        Sample point;
        point.piece = piece;
        point.elapsed_s = elapsed_s;
        for (int rank = Position; rank < RankCount; ++rank) {
            point.state[rank] = work_.curve.evaluate(piece, phase, rank);
        }
        return point;
    }

    /** @brief 在固定相位下累计各阶偏导，略过精确零向量。
     * @param piece 当前段。
     * @param phase 归一化相位。
     * @param seeds 已计入测度的物理状态偏导。
     */
    void scatter(Index piece, double phase, const Jet &seeds) {
        for (int rank = Position; rank < RankCount; ++rank) {
            if (!seeds[rank].isZero(0.0)) {
                work_.curve.addSampleGradient(piece, phase, rank, seeds[rank],
                                              work_.partials, work_.direct);
            }
        }
    }

    /** @brief 共享当前样本，在固定相位下汇总所有积分项。
     * @param point 世界系物理样本。
     * @param phase 局部相位。
     * @param weight 无量纲梯形权重。
     */
    void integrate(const Sample &point, double phase, double weight) {
        const Index piece = point.piece;
        const double duration_s = work_.curve.durations()(piece);
        const double measure_s = weight * duration_s;
        Differential combined;
        if (problem_.policy.mode == Mode::Dense) {
            for (const auto &plane : problem_.corridors[piece]) {
                combined.cost += penalize(problem_.policy, Position, plane, point.state[Position],
                                          work_.report, combined.state[Position], measure_s);
            }
            for (int rank = Velocity; rank < RankCount; ++rank) {
                combined.cost += penalize(problem_.policy, rank, Plane{}, point.state[rank],
                                          work_.report, combined.state[rank], measure_s);
            }
        }

        // 时间偏导在固定状态下计算，绝对时刻另受前面所有段时长影响。
        for (const auto &term : problem_.integrals) {
            const auto diff = term(point);
            if (!diff.isValid()) {
                throw std::runtime_error("invalid integral differential");
            }
            work_.report.integral += measure_s * diff.cost;
            combined.cost += measure_s * diff.cost;
            combined.explicit_time += measure_s * diff.explicit_time;
            for (int rank = Position; rank < RankCount; ++rank) {
                combined.state[rank] += measure_s * diff.state[rank];
            }
        }
        work_.direct(piece) += combined.cost / duration_s + phase * combined.explicit_time;
        work_.prefix_seed(piece) += combined.explicit_time;
        scatter(piece, phase, combined.state);
    }

    /** @brief 固定事件时刻，从本次网格重新定位，内部结点取右段。
     * @param event 时间相对切换点，超出当前总时长时拒绝本次试探。
     * @param starts_s 各段起点和终点时间（秒）。
     */
    void addEvent(const Event &event, const std::vector<double> &starts_s) {
        if (event.elapsed_s > starts_s.back()) {
            throw std::domain_error("event beyond trajectory");
        }
        const auto next = std::upper_bound(starts_s.begin(), starts_s.end() - 1, event.elapsed_s);
        const Index piece = next - starts_s.begin() - 1;
        const double elapsed_s = event.elapsed_s - starts_s[piece];
        const double phase = std::min(1.0, elapsed_s / work_.curve.durations()(piece));
        const auto diff = event.evaluate(sample(piece, phase, event.elapsed_s));
        if (!diff.isValid()) {
            throw std::runtime_error("invalid event differential");
        }

        // 固定事件时钟，只有状态沿轨迹移动，显式时间偏导不参与。
        double movement = 0.0;
        for (int rank = Position; rank < RankCount; ++rank) {
            movement += diff.state[rank].dot(work_.curve.evaluate(piece, phase, rank + 1));
        }
        work_.report.event += diff.cost;
        work_.prefix_seed(piece) -= movement;
        work_.direct(piece) -= phase * movement;
        scatter(piece, phase, diff.state);
    }

    /** @brief 一次求积并反向扫描时间前缀，避免逐样本更新所有前段。 */
    void samples() {
        const bool integrate_terms = problem_.policy.mode == Mode::Dense || !problem_.integrals.empty();
        const auto &times_s = work_.curve.durations();
        std::vector<double> starts_s(times_s.size() + 1, 0.0);
        const int intervals = problem_.policy.intervals;
        for (Index piece = 0; piece < times_s.size(); ++piece) {
            starts_s[piece + 1] = starts_s[piece] + times_s(piece);
            if (!integrate_terms) {
                continue;
            }
            for (int step = 0; step <= intervals; ++step) {
                const double phase = double(step) / intervals;
                const double weight = (step == 0 || step == intervals) ? 0.5 : 1.0;
                const double elapsed_s = starts_s[piece] + phase * times_s(piece);
                integrate(sample(piece, phase, elapsed_s), phase, weight / intervals);
            }
        }

        // 事件和积分共享后缀和，当前段相位项已单独计入。
        for (const auto &event : problem_.events) {
            addEvent(event, starts_s);
        }
        double suffix = 0.0;
        for (Index piece = times_s.size(); piece-- > 0;) {
            work_.direct(piece) += suffix;
            suffix += work_.prefix_seed(piece);
        }
    }

    /** @brief 累加物理变量上的解析项，不重复执行伴随解。
     * @param variables 当前内点与物理秒数。
     * @param[in,out] gradient 全部物理变量及边界的偏导。
     */
    void regularize(const Variables &variables, Gradient &gradient) {
        const auto &weights = problem_.policy.weights;
        const auto &times_s = variables.durations_s;
        work_.report.time = weights.time * times_s.sum();
        gradient.durations.array() += weights.time;
        if (weights.energy > 0.0) {
            work_.report.energy = weights.energy * minimumEnergy(work_.curve, energy_gradient_);
            gradient.points += weights.energy * energy_gradient_.points;
            gradient.durations += weights.energy * energy_gradient_.durations;
            gradient.head += weights.energy * energy_gradient_.head;
            gradient.tail += weights.energy * energy_gradient_.tail;
        }

        // 引导点固定在请求中，热启动不得修改正则项中心。
        if (weights.attraction > 0.0) {
            const Points displacement_m = variables.points_m - problem_.guide.points_m;
            work_.report.knots = 0.5 * weights.attraction * displacement_m.squaredNorm();
            gradient.points += weights.attraction * displacement_m;
        }
        if (weights.time_ratio > 0.0) {
            for (Index piece = 1; piece < times_s.size(); ++piece) {
                const double ratio = std::log(times_s(piece) / times_s(piece - 1));
                work_.report.knots += 0.5 * weights.time_ratio * ratio * ratio;
                gradient.durations(piece) += weights.time_ratio * ratio / times_s(piece);
                gradient.durations(piece - 1) -= weights.time_ratio * ratio / times_s(piece - 1);
            }
        }
    }

public:
    /** @brief 冻结一次离线请求，校验失败抛参数异常。
     * @param problem 按值接收，用户回调负责外部捕获的有效期。
     */
    explicit Objective(Request problem)
        : problem_(checked(std::move(problem))), hull_(problem_.policy) {}

    /** @brief 统一求值并传播物理梯度，实例不可重入。
     * @param variables 世界系内点（米）与独立段时长（秒）。
     * @param[out] gradient 调用方持有的全量梯度，失败时不可读取。
     * @return 已加权的代价分项副本，非法试探或非有限结果抛异常。
     */
    Breakdown evaluate(const Variables &variables, Gradient &gradient) {
        if (variables.durations_s.size() != problem_.guide.durations_s.size()) {
            throw std::invalid_argument("incompatible decision");
        }
        work_.reset(variables.durations_s.size());
        const auto mapped = problem_.resolve(variables);
        work_.curve.generate(variables.points_m, mapped.value.head, mapped.value.tail, variables.durations_s);
        if (problem_.policy.mode != Mode::Dense) {
            hull_.accumulate(problem_.corridors, work_);
        }
        const bool custom = !problem_.integrals.empty() || !problem_.events.empty();
        if (problem_.policy.mode == Mode::Dense || custom) {
            samples();
        }

        // 全部局部种子只做一次转置追赶。无激活项时直接进入解析域。
        if (custom || work_.report.active > 0) {
            work_.curve.backward(work_.partials, work_.direct, gradient);
        } else {
            gradient.points.setZero(variables.points_m.rows(), Vector::RowsAtCompileTime);
            gradient.durations.setZero(variables.durations_s.size());
            gradient.head.setZero();
            gradient.tail.setZero();
        }
        regularize(variables, gradient);

        // 先合并能量和约束，再做低维雅可比转置乘。总时长项对所有物理段贡献相同。
        const auto pull = [&](const BoundaryPair<Degree> &column) {
            return column.cost + gradient.head.cwiseProduct(column.head).sum()
                + gradient.tail.cwiseProduct(column.tail).sum();
        };
        work_.report.boundary = mapped.value.cost;
        extra_.resize(variables.boundary.size());
        if (problem_.boundary) {
            gradient.durations.array() += pull(mapped.duration);
            for (Index column = 0; column < extra_.size(); ++column) {
                extra_(column) = pull(mapped.columns[column]);
            }
        }
        if (!extra_.allFinite() || !gradient.isValid() || !work_.isValid()) {
            throw std::runtime_error("non-finite objective");
        }
        return work_.report;
    }

    /** @brief 读取最近成功试探的附加决策梯度。
     * @return 只读借用至下一次求值或析构，固定边界为空。
     */
    const Eigen::VectorXd &boundaryGradient() const {
        return extra_;
    }

    /** @brief 查看最近成功评价的曲线。
     * @return 只读借用至下次评价或析构，评价失败后不可读取。
     */
    const Curve &curve() const {
        return work_.curve;
    }
};

}  // namespace motion_planner::optimization
