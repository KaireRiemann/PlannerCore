#pragma once
#include "global_history_map/block_hash.hpp"
namespace history {
struct Query;
void eraseAttempts(Query& q,Index p,int d,uint16_t removed);
} // namespace history
