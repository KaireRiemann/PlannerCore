#pragma once
#include "boundary_codec.hpp"
#include <memory>
struct sqlite3;
namespace history {
class BlockCache;
struct CacheStats { size_t capacity, resident, hits, misses, evictions; };
struct Face { Index g; int dir; }; // -x,+x,-y,+y,-z,+z
struct Candidate { Face face; int attempts; int64_t retry_at; };
struct Summary { Block block; int faces; };
class History {
public:
    // id binds map UUID, epoch, origin, resolution and coordinate convention.
    History(const std::string& file, const std::string& id,size_t cache_blocks=256);
    CacheStats cacheStats() const;
    ~History();
    History(const History&) = delete;
    History& operator=(const History&) = delete;
    Change commit(const std::vector<Delta>& changes);
    State at(Index g) const;
    std::vector<Span> known(Box interest) const;
    // 低频全图显示，直接遍历非空块，不挤占滑窗 LRU。
    std::vector<Index> occupiedSnapshot(size_t limit) const;
    std::vector<Summary> pending(std::optional<Block> after, int limit) const;
    std::vector<Candidate> candidates(Block b) const;
    // An attempt is not evidence that the unknown side was observed.
    bool attempted(Face f, int64_t retry_at);
    // 已过重试时间的有效有向面。调用者在区域筛选后按块查询。
    std::vector<Candidate> ready(Block block, int64_t now) const;
private:
    std::unique_ptr<BlockCache> cache_;
    sqlite3* db_ = nullptr;
};
} // namespace history
