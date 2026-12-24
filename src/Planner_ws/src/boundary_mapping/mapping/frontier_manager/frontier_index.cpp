#include "frontier_index.hpp"
#include "frontier_task.hpp"
#include "global_history_map/sqlite.hpp"
#include <limits>
#include <algorithm>
namespace history {
namespace {
/** @brief 将一列旧面掩码追加到自由侧块，避免为每个面存三维坐标。
 * @param[in,out] retired 本事务的失效集。
 * @param column 世界列的块底格。
 * @param direction 有向法向编号。
 * @param mask 旧面消失的高度位图。
 */
void recordRemoval(Retired &retired, Index column, int direction, uint16_t mask) {
    auto &ids = retired[blockOf(column)];
    const FaceId first = faceId(column, direction);
    while (mask) {
        ids.push_back(first + face_directions * __builtin_ctz(mask));
        mask &= mask - 1;
    }
}
} // namespace
size_t updateIndex(Work &w, const std::vector<Delta> &delta, Retired *retired) {
    // 仅收集变化列及六邻域的旧面。

    constexpr int axis_z = 2;
    std::unordered_map<Index, Masks, Hash> old;
    for (const auto &change : delta) {
        Index g = change.g;
        int z = local(g[axis_z]);
        g[axis_z] -= z;
        old.try_emplace(g);
        for (int d = 0; d < 4; ++d) {
            Index n = g;
            n[d / 2] += d % 2 ? 1 : -1;
            old.try_emplace(n);
        }
        if (!z || z == N - 1) {
            g[axis_z] += z ? N : -N;
            old.try_emplace(g);
        }
    }
    for (auto &[p, m] : old) {
        m = extractFaces(w, p);
    }
    for (const auto &[g, s] : delta) {
        w.column(g).set(local(g[axis_z]), s);
        w.page(blockOf(g)).dirty = true;
    }
    // 对照新面掩码，按自由侧分组，不能仅凭总数是否变化判断失效。
    Query erase(w.db, "DELETE FROM attempts WHERE x=? AND y=? AND z>=? AND z<? AND d=? "
                      "AND (? & (1 << (z-?))) != 0");
    bool has_attempts = Query(w.db, "SELECT 1 FROM attempts LIMIT 1").row();
    for (const auto &[p, m] : old) {
        auto now = extractFaces(w, p);
        int diff = 0;
        for (int d = 0; d < 6; ++d) {
            diff += __builtin_popcount(now[d]) - __builtin_popcount(m[d]);
            uint16_t removed = m[d] & ~now[d];
            if (has_attempts && removed) {
                eraseAttempts(erase, p, d, removed);
            }
            if (retired && removed) {
                recordRemoval(*retired, p, d, removed);
            }
        }
        if (diff) {
            Page &owner = w.page(blockOf(p));
            owner.faces += diff;
            owner.dirty = true;
        }
    }
    return old.size();
}

std::vector<Summary> History::pending(std::optional<Block> after,int limit) const {
    if (limit<=0) throw std::invalid_argument("page size");
    Query q(db_,"SELECT x,y,z,nf FROM blocks INDEXED BY pending WHERE nf>0 AND "
                "(x,y,z)>(?,?,?) ORDER BY x,y,z LIMIT ?");
    q.bind(1,after.value_or(Block{std::numeric_limits<int>::min(),0,0})); q.bind(4,limit);
    std::vector<Summary> result;
    while (q.row()) result.push_back({{q.num(0),q.num(1),q.num(2)},q.num(3)});
    return result;
}
std::vector<Candidate> History::candidates(Block b) const {
    for (int v:b) if (v < -bound/N || v >= bound/N) throw std::out_of_range("block");
    Work w(db_,*cache_);
    const Page& page=w.page(b);
    std::vector<Candidate> out;
    if (!page.faces) return out;
    Index o=origin(b);
    Query q(db_,"SELECT x,y,z,d,tries,retry FROM attempts WHERE bx=? AND by=? AND bz=?");
    q.bind(1,b);
    std::unordered_map<int,std::pair<int,int64_t>> exceptions;
    while (q.row()) {
        int key=(col({q.num(0),q.num(1),0})*N+local(q.num(2)))*6+q.num(3);
        exceptions[key]={q.num(4),sqlite3_column_int64(q.s,5)};
    }
    for (int i=0;i<N*N;++i) if (page.tile[i].free) {
        Index p{o[0]+i%N,o[1]+i/N,o[2]};
        auto m=extractFaces(w,p);
        for (int d=0;d<6;++d) while (m[d]) {
            int z=__builtin_ctz(m[d]);
            Candidate item{{{p[0],p[1],p[2]+z},d},0,0};
            auto it=exceptions.find((i*N+z)*6+d);
            if (it!=exceptions.end()) {
                item.attempts=it->second.first; item.retry_at=it->second.second;
            }
            out.push_back(item); m[d]&=m[d]-1;
        }
    }
    if (int(out.size())!=page.faces) throw std::logic_error("frontier index mismatch");
    return out;
}
} // namespace history
