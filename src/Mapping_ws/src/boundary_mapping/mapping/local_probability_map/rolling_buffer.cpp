#include "rolling_buffer.hpp"

namespace mapping {
using S=State;
RollingBuffer::RollingBuffer(const Config& c)
    :cfg(c),slots(c.blocks[0]*c.blocks[1]*c.blocks[2]),lookup(slots.size()),
     observations_(c.observation_frames,c.blocks,c.resolution,c.range,c.min_chord_fraction,c.model),
     staging(slots.size()),
     min_chord(c.observation_frames ? c.resolution*c.min_chord_fraction : 0.) {}
Index RollingBuffer::grid(Point p) const { return quantize(p,cfg.resolution); }
size_t RollingBuffer::address(Block b) const { return ringAddress(b,cfg.blocks); }
void RollingBuffer::bind(Box box) {
    win=box;
    size_t i=0;
    for (int z=win.lo[2]/N;z<win.hi[2]/N;++z)
    for (int y=win.lo[1]/N;y<win.hi[1]/N;++y)
    for (int x=win.lo[0]/N;x<win.hi[0]/N;++x)
        lookup[i++]=static_cast<uint16_t>(address({x,y,z}));
}
bool RollingBuffer::contains(Index g) const { return inside(win,g); }
float RollingBuffer::logOdds(Index g) const {
    if (!contains(g)) throw std::out_of_range("outside local window");
    return slots[address(blockOf(g))].odds[cellOffset(g)];
}

void RollingBuffer::restore(Box box,const std::vector<Span>& spans,Stats& stats) {
    for (int x=box.lo[0];x<box.hi[0];x+=N)
    for (int y=box.lo[1];y<box.hi[1];y+=N)
    for (int z=box.lo[2];z<box.hi[2];z+=N)
        slots[address(blockOf({x,y,z}))].odds.fill(0.f);
    for (auto run:spans) {
        float prior=run.value==S::Free ?
            std::nextafter(cfg.model.free_limit,cfg.model.low) : cfg.model.occ_limit;
        for (Index p=run.begin;p[2]<run.end_z;++p[2]) {
            slots[address(blockOf(p))].odds[cellOffset(p)]=prior;
            ++stats.restored;
        }
    }
}

void RollingBuffer::add(Index g,const Point* endpoint,double chord,Stats& stats) {
    const auto slot=lookup[relative(g)];
    Slot& tile=slots[slot];
    if (!tile.batch) {
        const auto b=blockOf(g);
        if (pool.empty()) tile.batch=std::make_unique<HitPriorityBatch>(cfg.model);
        else { tile.batch=std::move(pool.back()); pool.pop_back(); }
        active.push_back(b);
        if (current) current->activate(slot,b);
    }
    int i=cellOffset(g);
    ++stats.visits;
    if (current) current->record(slot,i,tile.odds[i],endpoint,chord);
    stats.counted+=tile.batch->add(i,endpoint!=nullptr,tile.odds[i]);
}

RollingBuffer::VoteTile& RollingBuffer::activateVotes(size_t key,Index g) {
    if (active.size()==vote_pool.size()) vote_pool.push_back(std::make_unique<VoteTile>());
    auto& tile=*vote_pool[active.size()];
    const auto slot=lookup[key];
    tile.odds=slots[slot].odds.data();
    staging[key]=&tile;
    active.push_back(blockOf(g));
    if (current) current->activate(slot,active.back());
    return tile;
}

void RollingBuffer::stageHit(Index g,const Point& point,uint32_t sequence,Stats& stats) {
    ++stats.visits;
    ++stats.counted;
    const auto key=relative(g);
    auto* tile=staging[key];
    if (!tile) tile=&activateVotes(key,g);
    const int i=cellOffset(g);
    auto& word=tile->cells[i];
    if (word&Hit) {
        ++hit_votes[word&Payload].count;
        return;
    }
    if (!word) tile->mark(i);
    const float old=tile->odds[i];
    if (current) current->samples.push_back({point,old});
    if (old!=cfg.model.low) stats.counted+=word&Payload;
    else if (cfg.ray_updates!=RayUpdates::Block) word|=Low;
    word=(word&~Payload)|Hit|uint32_t(hit_votes.size());
    hit_votes.push_back({old==cfg.model.low ? 0u : sequence,1});
}

std::vector<Delta> RollingBuffer::flushVotes(Stats& stats,bool emit_history) {
    std::vector<Delta> confirmed;
    for (Block b:active) {
        const auto key=relative(worldCell(b,0));
        const auto slot=lookup[key];
        auto& odds=slots[slot].odds;
        auto& tile=*staging[key];
        for (int w=0;w<64;++w) {
            for (auto bits=tile.touched[w];bits;bits&=bits-1) {
                const int i=64*w+__builtin_ctzll(bits);
                const uint32_t word=tile.cells[i];
                tile.cells[i]=0;
                const float old=odds[i];
                stats.pass_cells+=bool(word&Passed);
                if (current) current->recordBatch(slot,i,old,word&Hit,word&Passed,word&Qualified);
                int32_t votes;
                if (word&Hit) votes=hit_votes[word&Payload].count;
                else {
                    if (old==cfg.model.low) continue;
                    stats.counted+=word&Payload;
                    votes=-int32_t(word&Payload);
                }
                ++stats.fused;
                odds[i]=cfg.model.posterior(old,votes);
                const auto now=cfg.model.classify(odds[i]);
                if (now!=cfg.model.classify(old)) {
                    ++stats.transitions;
                    if (emit_history && now!=S::Unknown) confirmed.push_back({worldCell(b,i),now});
                }
            }
            tile.touched[w]=0;
        }
        staging[key]=nullptr;
    }
    hit_votes.clear();
    current=nullptr;
    active.clear();
    return confirmed;
}

std::vector<Delta> RollingBuffer::flush(Stats& stats,bool emit_history) {
    // 临时存储有效载荷。选择一种计数池，块池跨帧复用。
    const bool staged=!active.empty() && staging[relative(worldCell(active.front(),0))];
    const auto direct_tiles=pool.size()+(staged ? 0 : active.size());
    stats.scratch_bytes+=staging.capacity()*sizeof(VoteTile*)+hit_votes.capacity()*sizeof(HitVotes)
        +vote_pool.size()*sizeof(VoteTile)+direct_tiles*sizeof(HitPriorityBatch);
    if (staged) return flushVotes(stats,emit_history);
    std::vector<Delta> confirmed;
    for (Block b:active) {
        Slot& s=slots[address(b)];
        stats.fused+=s.batch->flush(s.odds,[&](int i,S,S now) {
            ++stats.transitions;
            if (!emit_history || now==S::Unknown) return; // retain the last confirmed history
            Index g=worldCell(b,i);
            confirmed.push_back({g,now});
        });
        pool.push_back(std::move(s.batch));
    }
    current=nullptr;
    active.clear();
    return confirmed;
}
} // namespace mapping
