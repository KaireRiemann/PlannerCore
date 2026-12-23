#include "block_cache.hpp"
#include "sqlite.hpp"

namespace history {
Page BlockCache::read(sqlite3* db,Block b) {
    auto it=entries.find(b);
    if (it!=entries.end()) {
        ++counters.hits;
        order.splice(order.begin(),order,it->second.where);
        return it->second.page;
    }
    ++counters.misses;
    Page p;
    Query q(db,"SELECT data,nf FROM blocks WHERE x=? AND y=? AND z=?");
    q.bind(1,b);
    if (q.row()) { p.present=true; p.tile=unpack(q.bytes(0)); p.faces=q.num(1); }
    if (!counters.capacity) return p;
    if (entries.size()==counters.capacity) {
        entries.erase(order.back());
        order.pop_back();
        ++counters.evictions;
    }
    order.push_front(b);
    try { entries.emplace(b,Entry{p,order.begin()}); }
    catch (...) { order.pop_front(); throw; }
    counters.resident=entries.size();
    return p;
}
void BlockCache::committed(Block b,const Page& page) noexcept {
    auto it=entries.find(b);
    if (it==entries.end()) return;
    it->second.page=page;
    it->second.page.dirty=false;
}
CacheStats History::cacheStats() const { return cache_->stats(); }
} // namespace history
