#pragma once
#include "history_storage.hpp"
#include <list>
#include <unordered_map>
namespace history {
struct Page { Tile tile{}; int faces=0; bool dirty=false, present=false; };

// 只缓存已提交的页。每次运算在独立工作集内修改，提交成功才刷新缓存。
class BlockCache {
    using List=std::list<Block>;
    struct Entry { Page page; List::iterator where; };
    List order;
    std::unordered_map<Block,Entry,Hash> entries;
    CacheStats counters{};
public:
    explicit BlockCache(size_t capacity) { counters.capacity=capacity; }
    Page read(sqlite3* db, Block b);
    void committed(Block b,const Page& page) noexcept;
    CacheStats stats() const { return counters; }
};
struct Work {
    sqlite3* db;
    BlockCache& cache;
    std::unordered_map<Block,Page,Hash> pages;
    Work(sqlite3* p,BlockCache& c):db(p),cache(c) {}
    Page& page(Block b) {
        auto [it,fresh]=pages.try_emplace(b);
        if (fresh) it->second=cache.read(db,b);
        return it->second;
    }
    Column& column(Index g) { return page(blockOf(g)).tile[col(g)]; }
};
} // namespace history
