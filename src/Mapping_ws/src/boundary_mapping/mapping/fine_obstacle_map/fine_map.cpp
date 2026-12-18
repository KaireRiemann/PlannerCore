#include "fine_map.hpp"
#include "local_probability_map/raycast.hpp"

namespace mapping {
namespace {
Config fineConfig(Config c) {
    for (int n:c.blocks)
        if (n<3) throw std::invalid_argument("fine grid requires >=3 coarse blocks per axis");
    c.blocks={3,3,3};
    c.resolution*=0.5;
    c.fine_grid=false;
    if (c.resolution<=0) throw std::invalid_argument("invalid fine resolution");
    return c;
}
}
FineMap::FineMap(const Config& coarse):cfg(fineConfig(coarse)),buffer(cfg) {}

void FineMap::prepare(Point origin,uint64_t stamp_ns,Stats& stats) {
    Stats near;
    const auto center=blockOf(buffer.grid(origin));
    Box next;
    for (int a=0;a<3;++a) {
        next.lo[a]=(center[a]-1)*N;
        next.hi[a]=(center[a]+2)*N;
    }
    if (!ready || next.lo!=buffer.window().lo) {
        stats.fine_shifted=ready;
        if (!ready) buffer.restore(next,{},near);
        else for (const Box& b:slide(buffer.window(),next).incoming) buffer.restore(b,{},near);
        buffer.bind(next);
        ready=true;
    }
    buffer.beginFrame(origin,stamp_ns);
}

void FineMap::castIndependent(Point origin,const std::vector<Point>& cloud,Stats& near) {
    // 远处端点也可能从近场穿过。按近场边界截断，不把截断点当命中。
    for (const auto& p:cloud) raycast(buffer,cfg,origin,p,near);
}

void FineMap::castHierarchical(RollingBuffer& coarse,const Config& config,Point origin,
                               const std::vector<Point>& cloud,Stats& stats,Stats& near) {
    castScan(coarse,buffer,config,origin,cloud,stats,near);
}

void FineMap::finish(Stats& stats,Stats& near) {
    buffer.flush(near,false);
    stats.fine_rays=near.rays;
    stats.fine_hits=near.hits;
    stats.fine_visits=near.visits;
    stats.fine_counted=near.counted;
    stats.fine_fused=near.fused;
    stats.fine_pass_cells=near.pass_cells;
    stats.fine_fast_skips=near.fast_skips;
    stats.scratch_bytes+=near.scratch_bytes;
    stats.block_runs+=near.block_runs;
}

LayerView FineMap::summarize(Index g,State coarse) const {
    LayerView view{coarse};
    validate(g);
    const Index base{2*g[0],2*g[1],2*g[2]};
    // 两层边界均对齐到父格完整边界，8 个子格同时在窗内或同时在窗外。
    if (!ready || !buffer.contains(base)) return view;
    view.refined=true;
    for (int k=0;k<8;++k) {
        const auto s=local({base[0]+(k&1),base[1]+((k>>1)&1),base[2]+(k>>2)});
        view.occupied+=s==State::Occupied;
        view.free+=s==State::Free;
    }
    return view;
}
} // namespace mapping
