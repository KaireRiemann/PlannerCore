#include "frontier_index.hpp"
#include "frontier_task.hpp"
#include "global_history_map/sqlite.hpp"
#include <limits>
#include <algorithm>
namespace history {
void eraseAttempts(Query& q,Index p,int d,uint16_t removed) {
    check(q.db,sqlite3_reset(q.s));
    q.bind(1,p); q.bind(4,p[2]+N); q.bind(5,d); q.bind(6,removed); q.bind(7,p[2]);
    q.row();
}
bool History::attempted(Face f,int64_t retry_at) {
    validate(f.g);
    if (f.dir<0 || f.dir>=6) throw std::invalid_argument("direction");
    Tx tx(db_);
    Work w(db_,*cache_);
    Index p=f.g;
    int z=local(p[2]); p[2]-=z;
    if (!(extractFaces(w,p)[f.dir]&(1u<<z))) return false;
    Query q(db_,"INSERT INTO attempts VALUES(?,?,?,?,1,?,?,?,?) ON CONFLICT(x,y,z,d) "
                "DO UPDATE SET tries=tries+1,retry=excluded.retry");
    q.bind(1,f.g); q.bind(4,f.dir); q.bind(5,retry_at); q.bind(6,blockOf(f.g)); q.row();
    tx.commit();
    return true;
}

std::vector<Candidate> History::ready(Block b,int64_t now) const {
    // 先恢复全量几何候选，重试时间与持久休眠是独立的调度约束。
    auto items = candidates(b);
    const auto page = views_->load(b);
    const auto deferred = [&](const Candidate &candidate) {
        const auto &face = candidate.face;
        const auto found = page.find(faceId(face.g, face.dir));
        return candidate.retry_at > now || (found != page.end() && found->second.dormant);
    };
    items.erase(std::remove_if(items.begin(), items.end(), deferred), items.end());
    return items;
}
} // namespace history
