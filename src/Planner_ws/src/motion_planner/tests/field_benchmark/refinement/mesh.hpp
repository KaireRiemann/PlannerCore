#pragma once
#include "core/solve.hpp"

namespace forest {
enum class Edit { Preserve, Split, Merge };

/** @brief 以已证全局场解为新引导，尝试改变一个节点，不携带原证明。
 * @param source 仅含相同工作区平面的解绑问题，首尾静止。
 * @param state 当前可行解，世界系米和秒。
 * @param edit 保持、拆分高弯曲段或移除低插值偏差内点。
 * @return 同一时域上独立问题，段数或最短时间不允许修改时为空。
 */
std::optional<Problem> propose(const Problem &source, const opt::Variables &state, Edit edit);
}
