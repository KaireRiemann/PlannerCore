#pragma once
#include <algorithm>
#include <cmath>
#include <optional>
#include <stdexcept>
#include <vector>

namespace forest {
struct Quality {
    double physical = 0;
    double snap = 0;
    double clearance_m = 0;
    bool meets_reserve = false;

    /** @brief 核对加权物理代价、四阶导平方积分与已证附加半边长。
     * @return 指标有限且满足物理范围。
     */
    bool isValid() const {
        return physical > 0 && snap >= 0 && clearance_m >= 0 &&
               std::isfinite(physical + snap + clearance_m);
    }
};

struct Selection {
    bool require_reserve = true;
    bool balance = true;
    double reference_m = 0;
    double cost_slack = 0.03;

    /** @brief 限定参考长度和相对代价容差。
     * @return 长度为正、容差非负且有限时为真。
     */
    bool isValid() const {
        return reference_m > 0 && cost_slack >= 0 && std::isfinite(reference_m + cost_slack);
    }
};

/** @brief 先过物理包络门，再在相对代价带内选择高余量、低 snap 候选。
 * @param pool 同地图、同端点、已经完整认证的候选指标。
 * @param policy 显式是否硬筛选及是否多目标比较。
 * @return 入选下标，无合格候选返回空。非法数值抛异常。
 */
inline std::optional<std::size_t> choose(const std::vector<Quality> &pool, Selection policy) {
    if (!policy.isValid()) {
        throw std::invalid_argument("invalid selection policy");
    }
    std::optional<std::size_t> best;
    for (std::size_t index = 0; index < pool.size(); ++index) {
        const auto &entry = pool[index];
        if (!entry.isValid()) {
            throw std::invalid_argument("invalid trajectory quality");
        }
        if (policy.require_reserve && !entry.meets_reserve) {
            continue;
        }
        if (!best || entry.physical < pool[*best].physical) {
            best = index;
        }
    }
    if (!best || !policy.balance) {
        return best;
    }

    // 用最低代价候选的能量归一化，分母为零时仅允许零能量的同类候选。
    const double limit = pool[*best].physical * (1 + policy.cost_slack);
    const double reference = pool[*best].snap;
    const auto utility = [&](const Quality &entry) {
        const double penalty = reference > 0 ? std::log1p(entry.snap / reference) : 0;
        return entry.clearance_m / policy.reference_m - penalty;
    };
    for (std::size_t index = 0; index < pool.size(); ++index) {
        const auto &entry = pool[index];
        if ((policy.require_reserve && !entry.meets_reserve) || entry.physical > limit ||
            (reference == 0 && entry.snap > 0)) {
            continue;
        }
        const auto &leader = pool[*best];
        if (utility(entry) > utility(leader) ||
            (utility(entry) == utility(leader) && entry.physical < leader.physical)) {
            best = index;
        }
    }
    return best;
}
}
