#include "view_store.hpp"
#include "sqlite.hpp"
#include <algorithm>

namespace history {
namespace {
constexpr int block_parameter = 1;
constexpr int payload_parameter = block_parameter + 3;
constexpr int first_column = 0;

/** @brief 在调用者事务内替换单块，不碰几何块和重试时间。
 * @param db 历史库持有的非空 SQLite 连接，调用期间有效。
 * @param block 自由侧块坐标。
 * @param page 完整页，无证据时释放该行。
 */
void replacePage(sqlite3 *db, Block block, const ViewPage &page) {
    Query write(db, page.empty() ? "DELETE FROM frontier_views WHERE x=? AND y=? AND z=?"
                                 : "INSERT OR REPLACE INTO frontier_views VALUES(?,?,?,?)");
    write.bind(block_parameter, block);
    if (!page.empty()) {
        write.bind(payload_parameter, packViews(page));
    }
    write.row();
}
} // namespace

ViewStore::ViewStore(sqlite3 *db) : db_(db) {
    tracking_ = Query(db_, "SELECT 1 FROM frontier_views LIMIT 1").row();
}

void ViewStore::activate(const std::string &policy) {
    if (policy.empty()) {
        throw std::invalid_argument("empty frontier policy");
    }
    const Bytes bytes(policy.begin(), policy.end());
    Tx transaction(db_);
    Query insert(db_, "INSERT OR IGNORE INTO meta VALUES(2,?)");
    insert.bind(1, bytes);
    insert.row();
    Query read(db_, "SELECT identity FROM meta WHERE k=2");
    if (!read.row() || read.bytes(first_column) != bytes) {
        throw std::runtime_error("frontier policy mismatch, use matching settings or a new map");
    }
    transaction.commit();
    tracking_ = true;
}

ViewPage ViewStore::load(Block block) const {
    Query read(db_, "SELECT data FROM frontier_views WHERE x=? AND y=? AND z=?");
    read.bind(block_parameter, block);
    if (!read.row()) {
        return {};
    }
    return unpackViews(read.bytes(first_column));
}

void ViewStore::save(const ViewPages &dirty) {
    if (dirty.empty()) {
        return;
    }
    if (!tracking_) {
        throw std::logic_error("inactive frontier archive");
    }
    Tx transaction(db_);
    for (const auto &[block, page] : dirty) {
        replacePage(db_, block, page);
    }
    transaction.commit();
}

void ViewStore::retire(const Retired &removed) {
    // 一个跨块邻居可能同时消除多个面，同一所有者在此事务最多改写一次。
    for (const auto &[block, ids] : removed) {
        auto page = load(block);
        const size_t original_size = page.size();
        for (FaceId id : ids) {
            page.erase(id);
        }
        if (page.size() != original_size) {
            replacePage(db_, block, page);
        }
    }
}

void ViewStore::committed(Retired &&removed) noexcept {
    if (removed.empty()) {
        return;
    }
    for (auto &entry : removed) {
        std::sort(entry.second.begin(), entry.second.end());
    }
    recent_[revision_ % revision_count] = std::move(removed);
    ++revision_;
}

bool ViewStore::unchanged(uint64_t revision, Block block, FaceId id) const {
    if (revision > revision_ || revision_ - revision > revision_count) {
        return false;
    }
    for (; revision < revision_; ++revision) {
        const auto &changes = recent_[revision % revision_count];
        const auto iter = changes.find(block);
        if (iter == changes.end()) {
            continue;
        }
        const auto &ids = iter->second;
        if (std::binary_search(ids.begin(), ids.end(), id)) {
            return false;
        }
    }
    return true;
}

bool ViewStore::refresh(uint64_t revision, Block block, ViewPage &page) const {
    if (revision > revision_ || revision_ - revision > revision_count) {
        return false;
    }

    // 只处理历史提交中实际消失的法向，不能误删同一格的其他方向。
    for (; revision < revision_; ++revision) {
        const auto &changes = recent_[revision % revision_count];
        const auto iter = changes.find(block);
        if (iter == changes.end()) {
            continue;
        }
        for (FaceId id : iter->second) {
            page.erase(id);
        }
    }
    return true;
}
} // namespace history
