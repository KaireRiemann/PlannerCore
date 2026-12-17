#include "rolling_buffer.hpp"

namespace mapping {
using S=State;
RollingBuffer::RollingBuffer(const Config& c)
    :cfg(c),slots(c.blocks[0]*c.blocks[1]*c.blocks[2]),lookup(slots.size()),
     observations_(c.observation_frames,c.blocks,c.resolution,c.range,c.min_chord_fraction,c.model) {}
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
    const auto x=unsigned(g[0]-win.lo[0])/N;
    const auto y=unsigned(g[1]-win.lo[1])/N;
    const auto z=unsigned(g[2]-win.lo[2])/N;
    const auto slot=lookup[x+cfg.blocks[0]*(y+cfg.blocks[1]*z)];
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

std::vector<Delta> RollingBuffer::flush(Stats& stats,bool emit_history) {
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
