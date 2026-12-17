#pragma once
#include "global_history_map/block_cache.hpp"
namespace history {
using Masks=std::array<uint16_t,6>;
// p 是全局列的块内第 0 格。每个方向用 16 位表示空闲侧各格的前沿面。
Masks extractFaces(Work& w,Index p);
} // namespace history
