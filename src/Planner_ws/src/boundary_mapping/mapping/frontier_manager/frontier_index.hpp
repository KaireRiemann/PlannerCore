#pragma once
#include "frontier_extractor.hpp"
#include "global_history_map/view_store.hpp"
namespace history {
/** @brief 在同一事务内计算相邻列旧、新面差异并使暂缓记录过期。
 * @param[in,out] w 当前单写事务工作页。
 * @param delta 合并后的世界格变化。
 * @param[out] retired 借用至返回的可空输出，空时跳过持久观测失效跟踪。
 * @return 重算的世界列数。
 */
size_t updateIndex(Work &w, const std::vector<Delta> &delta, Retired *retired);
} // namespace history
