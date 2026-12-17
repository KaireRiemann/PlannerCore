#pragma once
#include "block_hash.hpp"
namespace history {
// A column contains 16 z bits per plane. This is temporary working memory.
struct Column {
    uint16_t free = 0, occupied = 0;
    uint16_t known() const { return free | occupied; }
    State get(int z) const;
    void set(int z, State s);
};
using Tile = std::array<Column, N*N>;
using Bytes = std::vector<uint8_t>;
Bytes pack(const Tile& t);
Tile unpack(const Bytes& data);
} // namespace history
