#pragma once
#include "boundary_codec.hpp"
#include <memory>
struct sqlite3;
namespace history {
class BlockCache;
class ViewStore;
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
    /** @brief 单写线程访问独立的观测持久层。
     * @return 借用至 History 析构，不可从评估线程调用。
     */
    ViewStore &viewStore() {
        return *views_;
    }
    /** @brief 查询已过重试时间且未休眠的几何前沿。
     * @param block 自由侧世界块号。
     * @param now 与 attempted 相同的调用方时间轴。
     * @return 可尝试的面副本，几何 candidates 保持全量。
     */
    std::vector<Candidate> ready(Block block, int64_t now) const;
private:
    std::unique_ptr<BlockCache> cache_;
    std::unique_ptr<ViewStore> views_;
    sqlite3* db_ = nullptr;
};
} // namespace history
