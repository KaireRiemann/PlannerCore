#include "history_storage.hpp"
#include "sqlite.hpp"
#include "view_store.hpp"
#include "block_cache.hpp"
#include "frontier_manager/frontier_index.hpp"
#include <algorithm>

namespace history {
using S = State;
/** @brief 在原几何库旁增建稀疏观测表，旧地图无需重编码。
 * @param file SQLite 路径或内存库标识。
 * @param id 带世界系与分辨率的地图标识，不一致时拒绝打开。
 * @param capacity 几何块 LRU 的最大页数。
 */
History::History(const std::string &file, const std::string &id, size_t capacity)
    : cache_(std::make_unique<BlockCache>(capacity)) {
    if (id.empty()) {
        throw std::invalid_argument("missing map id");
    }
    try {
        int rc = sqlite3_open(file.c_str(), &db_);
        check(db_, rc);
        // WAL 避免每批删除和重建回滚日志。每次 commit 仍要求同步到盘。
        exec(db_, "PRAGMA journal_mode=WAL");
        exec(db_, "PRAGMA synchronous=FULL");
        exec(db_, "PRAGMA cache_size=-4096");
        Tx tx(db_);
        exec(db_, R"(
            CREATE TABLE IF NOT EXISTS meta(k INTEGER PRIMARY KEY, identity BLOB);
            CREATE TABLE IF NOT EXISTS blocks(x INTEGER,y INTEGER,z INTEGER,data BLOB NOT NULL,
                nf INTEGER NOT NULL CHECK(nf>=0 AND nf<=24576),PRIMARY KEY(x,y,z)) WITHOUT ROWID;
            CREATE INDEX IF NOT EXISTS pending ON blocks(x,y,z) WHERE nf>0;
            CREATE TABLE IF NOT EXISTS frontier_views(
                x INTEGER,y INTEGER,z INTEGER,data BLOB NOT NULL,PRIMARY KEY(x,y,z)) WITHOUT ROWID;
            CREATE TABLE IF NOT EXISTS attempts(x INTEGER,y INTEGER,z INTEGER,d INTEGER,
                tries INTEGER,retry INTEGER,bx INTEGER,by INTEGER,bz INTEGER,
                PRIMARY KEY(x,y,z,d)) WITHOUT ROWID;
            CREATE INDEX IF NOT EXISTS by_block ON attempts(bx,by,bz);
        )");
        const std::string v = "z16-v1/" + id;
        const Bytes bytes(v.begin(), v.end());
        Query put(db_, "INSERT OR IGNORE INTO meta VALUES(1,?)");
        put.bind(1, bytes);
        put.row();
        Query get(db_, "SELECT identity FROM meta WHERE k=1");
        if (!get.row() || get.bytes(0) != bytes) {
            throw std::runtime_error("different map or codec");
        }
        views_ = std::make_unique<ViewStore>(db_);
        tx.commit();
    } catch (...) {
        sqlite3_close(db_);
        throw;
    }
}
/** @brief 单写线程销毁观测适配器后关闭唯一数据库连接。 */
History::~History() {
    views_.reset();
    sqlite3_close(db_);
}

/** @brief 单写事务提交占据变化，同时收回消失面的观测和重试记录。
 * @param changes 世界格分类变化，同格取最后一项。
 * @return 已提交的几何变更统计，失败时回滚且不推进观测代号。
 */
Change History::commit(const std::vector<Delta> &changes) {
    constexpr int axis_z = 2;
    std::unordered_map<Index, S, Hash> final;
    for (const auto &d : changes) {
        validate(d.g);
        if (int(d.value) > 2) {
            throw std::invalid_argument("bad state");
        }
        final[d.g] = d.value;
    }
    Tx tx(db_);
    Work w(db_, *cache_);
    std::vector<Delta> delta;
    for (const auto &[key, s] : final) {
        Index g = key;
        int z = local(g[axis_z]);
        if (w.column(g).get(z) == s) {
            continue;
        }
        delta.push_back({g, s});
    }
    // 仅在已有或正在累积观测时收集失效面。
    Retired removed;
    const size_t columns = updateIndex(w, delta, views_->tracking() ? &removed : nullptr);
    views_->retire(removed);

    // 几何页与观测页共享同一事务，提交前不触碰只读缓存。
    constexpr int key_parameter = 1;
    constexpr int data_parameter = key_parameter + 3;
    constexpr int faces_parameter = data_parameter + 1;
    size_t writes = 0;
    for (auto &[block, page] : w.pages) {
        if (!page.dirty) {
            continue;
        }
        const auto data = pack(page.tile);
        const bool absent = data.size() == 1 && data.front() == 0;
        page.present = !absent;
        if (absent && page.faces) {
            throw std::logic_error("stale count");
        }
        Query write(db_, absent ? "DELETE FROM blocks WHERE x=? AND y=? AND z=?"
                                : "INSERT OR REPLACE INTO blocks VALUES(?,?,?,?,?)");
        write.bind(key_parameter, block);
        if (!absent) {
            write.bind(data_parameter, data);
            write.bind(faces_parameter, page.faces);
        }
        write.row();
        ++writes;
    }

    // 数据和失效代号同步生效。
    tx.commit();
    views_->committed(std::move(removed));
    for (const auto &[b, page] : w.pages) {
        if (page.dirty) {
            cache_->committed(b, page);
        }
    }
    return {delta.size(), columns, writes};
}

State History::at(Index g) const {
    validate(g);
    return cache_->read(db_,blockOf(g)).tile[col(g)].get(local(g[2]));
}
std::vector<Index> History::occupiedSnapshot(size_t limit) const {
    Query q(db_,"SELECT x,y,z,data FROM blocks ORDER BY x,y,z");
    std::vector<Index> out;
    while (out.size()<limit && q.row()) {
        const auto base=origin({q.num(0),q.num(1),q.num(2)});
        const Tile tile=unpack(q.bytes(3));
        for (int i=0;i<N*N;++i) {
            for (unsigned bits=tile[i].occupied;bits;bits&=bits-1) {
                out.push_back({base[0]+i%N,base[1]+i/N,base[2]+__builtin_ctz(bits)});
                if (out.size()==limit) return out;
            }
        }
    }
    return out;
}
std::vector<Span> History::known(Box box) const {
    checkBox(box);
    auto lo=blockOf(box.lo), end=box.hi;
    for (int& v:end) --v;
    auto hi=blockOf(end);
    std::vector<Span> out;
    // Exact key lookups bound the work by the requested box, not historical extent.
    for (int x=lo[0];x<=hi[0];++x)
    for (int y=lo[1];y<=hi[1];++y)
    for (int z=lo[2];z<=hi[2];++z) {
        auto page=cache_->read(db_,Block{x,y,z});
        if (!page.present) continue;
        const Tile& t=page.tile;
        int start=std::max(0,box.lo[2]-z*N), stop=std::min(N,box.hi[2]-z*N);
        unsigned clip=(1u<<stop)-(1u<<start);
        for (int i=std::max(x*N,box.lo[0]);i<std::min(x*N+N,box.hi[0]);++i)
        for (int j=std::max(y*N,box.lo[1]);j<std::min(y*N+N,box.hi[1]);++j) {
            auto c=t[col({i,j,0})];
            unsigned bits=c.known()&clip;
            while (bits) {
                int first=__builtin_ctz(bits);
                S s=c.get(first);
                unsigned plane=s==S::Free ? c.free : c.occupied;
                int last=first+__builtin_ctz(~((plane&clip)>>first));
                out.push_back({{i,j,z*N+first},z*N+last,s});
                bits &= ~((1u<<last)-1);
            }
        }
    }
    return out;
}
} // namespace history
