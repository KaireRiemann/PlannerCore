#pragma once
// C++17 history core. One owner, one writer, one fixed map frame per DB.
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>
#include <stdexcept>
#include <cstddef>
namespace history {
using Index = std::array<int, 3>;
using Block = Index;
constexpr int N = 16;
enum class State : uint8_t { Unknown, Free, Occupied };
struct Box { Index lo, hi; };  // half-open voxel bounds
struct Delta { Index g; State value; };  // Unknown only for explicit revocation
struct Span { Index begin; int end_z; State value; };
struct Change { size_t voxels, columns, rows_written; };
struct Shift { std::vector<Box> outgoing, incoming; };

Shift slide(Box before, Box after);
constexpr int bound = 1 << 28; // leave room for halo arithmetic
inline void validate(Index p) {
    for (int x : p) if (x < -bound || x >= bound) throw std::out_of_range("grid");
}
inline bool valid(Box a) {
    for (int i=0; i<3; ++i) if (a.lo[i] >= a.hi[i]) return false;
    return true;
}
inline void checkBox(Box b) {
    validate(b.lo); validate(b.hi);
    if (!valid(b)) throw std::invalid_argument("empty box");
}
inline int local(int x) { return (x%N+N)%N; }
inline int col(Index g) { return local(g[0])+N*local(g[1]); }
inline Index origin(Block b) { for (int& v:b) v*=N; return b; }
struct Hash {
    size_t operator()(Index p) const noexcept {
        uint64_t h=14695981039346656037ULL;
        for (int i:p) h=(h ^ uint32_t(i))*1099511628211ULL;
        return size_t(h ^ (h>>32));
    }
};
inline Block blockOf(Index g) {
    for (int& v:g) v=v/N-(v%N<0);
    return g;
}
} // namespace history
