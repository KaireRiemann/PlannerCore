#pragma once
#include "frontier_extractor.hpp"
namespace history {
// 在同一事务内计算相邻列旧、新面差异，并让失效面的暂缓记录过期。
size_t updateIndex(Work& w,const std::vector<Delta>& delta);
} // namespace history
