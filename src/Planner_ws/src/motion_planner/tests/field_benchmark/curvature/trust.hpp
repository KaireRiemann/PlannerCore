#pragma once
#include "core/solve.hpp"

namespace forest {
/** @brief 在当前逆拟牛顿度量给出的下降射线上解半径受限子问题，按实际与预测下降比收缩或扩大。
 * @param coordinates 固定的无量纲坐标。
 * @param initial 编码后的初值。
 * @param budget 原后端共享的迭代、求值和回溯上限。
 * @param evaluate 串行物理目标回调，仅成功时写入同步梯度。
 * @param accepted 连续认证与稳定观察器，拒绝试探不调用。
 * @param inverse 接受点上的结构化初始逆作用。
 * @param[in,out] stats 仅本次求解的半径及拒绝计数。
 * @return 最后接受的决策及明确退出原因，是否可交付另由认证器判定。
 */
template<typename Evaluate>
opt::Solution trustMinimize(const opt::Coordinates &coordinates, const opt::Decision &initial,
                            const opt::Budget &budget, Evaluate evaluate, const opt::Accepted &accepted,
                            const opt::InitialInverse &inverse, TrustStats &stats) {
    // 1. 以一个无量纲坐标单位起步。仅对正曲率割线更新有限记忆。
    constexpr double accept_ratio = 0.1;
    constexpr double shrink_ratio = 0.25;
    constexpr double expand_ratio = 0.75;
    constexpr double expansion = 2;
    opt::Solution current;
    current.decision = initial;
    current.evaluations = 1;
    if (!budget.isValid() || !opt::detail::probe(coordinates, evaluate, current)) {
        return current;
    }

    std::deque<opt::detail::Update> history;
    std::deque<double> costs;
    while (true) {
        // 2. 采用与 Wolfe 组一致的物理停止条件、相对停滞窗口及预算。
        if (const auto stop = accepted(current)) {
            current.stop = *stop;
            return current;
        }
        const bool stationary = current.gradient.lpNorm<Eigen::Infinity>() <= budget.gradient_tolerance;
        if (stationary || current.iterations >= budget.iterations) {
            current.stop = stationary ? opt::Stop::Gradient : opt::Stop::Iterations;
            return current;
        }
        if (static_cast<int>(costs.size()) == budget.past) {
            const double reference = std::max(1.0, std::abs(current.cost));
            if (costs.front() - current.cost <= budget.relative_tolerance * reference) {
                current.stop = opt::Stop::Stalled;
                return current;
            }
            costs.pop_front();
        }
        costs.push_back(current.cost);

        // 3. 拒绝点会覆盖工作区，在所有重试期间冻结方向和模型，直至得到新接受点。
        const auto direction = opt::detail::direction(current, inverse, history);
        const double length = direction.norm();
        const double decrease = -current.gradient.dot(direction);
        if (!(length > 0 && decrease > 0 && std::isfinite(length) && std::isfinite(decrease))) {
            current.stop = opt::Stop::Stalled;
            return current;
        }
        opt::Solution trial;
        bool improved = false;
        for (int retry = 0; retry < budget.backtracks; ++retry) {
            if (current.evaluations >= budget.evaluations || opt::detail::expired(budget)) {
                current.stop = opt::detail::expired(budget) ? opt::Stop::Deadline : opt::Stop::Evaluations;
                return current;
            }
            const double scale = std::min(1.0, stats.radius / length);
            const double predicted = decrease * scale * (1 - 0.5 * scale);
            trial.decision = current.decision + scale * direction;
            ++current.evaluations;
            double ratio = 0;
            if (predicted > 0 && opt::detail::probe(coordinates, evaluate, trial)) {
                ratio = (current.cost - trial.cost) / predicted;
            }

            // 只在触及边界且模型可信时扩张，数值失效一律缩小到已试步长的四分之一。
            if (!std::isfinite(ratio) || ratio < shrink_ratio) {
                stats.radius = shrink_ratio * scale * length;
                ++stats.shrinks;
            } else if (ratio > expand_ratio && length >= stats.radius) {
                stats.radius *= expansion;
                ++stats.expands;
            }
            if (std::isfinite(ratio) && ratio >= accept_ratio) {
                improved = true;
                break;
            }
            ++stats.rejects;
        }
        if (!improved) {
            current.stop = opt::Stop::Stalled;
            return current;
        }

        // 4. 只有真实下降且被接受的两端才形成割线，拒绝步绝不污染历史。
        opt::detail::Update update;
        update.step = trial.decision - current.decision;
        update.difference = trial.gradient - current.gradient;
        update.curvature = update.step.dot(update.difference);
        if (update.isValid()) {
            history.push_back(std::move(update));
            if (static_cast<int>(history.size()) > budget.history) {
                history.pop_front();
            }
        }
        current.gradient.swap(trial.gradient);
        current.decision.swap(trial.decision);
        current.cost = trial.cost;
        ++current.iterations;
    }
}
}
