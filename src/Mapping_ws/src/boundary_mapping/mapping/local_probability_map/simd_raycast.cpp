#include "raycast.hpp"
#include "ray_extent.hpp"

#if defined(__x86_64__) && defined(__GNUC__) && !defined(MAPPING_DISABLE_SIMD)
#include <immintrin.h>
#define PACKET_FN __attribute__((target("avx512f,bmi2,popcnt")))
namespace mapping {
bool simdAvailable() {
    return __builtin_cpu_supports("avx512f") && __builtin_cpu_supports("bmi2")
        && __builtin_cpu_supports("popcnt");
}

namespace {
// 窗内每轴至多 63×16=1008 格，10 位坐标加 1 位越界保护。
// 内部使用 64 位。有效索引只占 32 位，暂存时复用空闲的 bit 10 表示有效穿越。
static_assert(N==16,"packed traces assume 16 cells per block");
constexpr int Width=8;
constexpr uint64_t axes=1ull+(1ull<<11)+(1ull<<22);
constexpr uint64_t guards=axes<<10;
constexpr uint32_t qualified=1u<<10;
constexpr uint32_t cellMask=axes*15;
constexpr uint32_t tileMask=axes*1008;

uint64_t pack(Index g,Index lo={}) {
    uint64_t v=0;
    for (int a=0;a<3;++a) v+=uint64_t(g[a]-lo[a])<<(11*a);
    return v;
}
uint64_t bias(Box w) { return guards-pack(w.hi,w.lo); }
// 单调的三轴步进在每个格内最多输出一次。各路使用独立连续区间。
int capacity(Box w) {
    int n=0;
    for (int a=0;a<3;++a) n+=w.hi[a]-w.lo[a];
    return n;
}
struct alignas(64) Input {
    uint64_t pos[Width],stop[Width],offset[Width];
    double cross[3][Width],end[Width];
    __mmask8 lanes=0;
};
struct alignas(64) Directions {
    uint64_t delta[3][Width];
    double stride[3][Width];
};
struct Trace {
    Box win;
    int size;
    std::vector<uint32_t> events;
    explicit Trace(Box w):win(w),size(capacity(w)),events(size*Width) {}
};
struct alignas(64) Batch {
    Directions dir{};
    Input inner{},outer{};
    Extent small[Width]{},large[Width]{};
};

void prepare(Batch& b,int k,const Config& cfg,RollingBuffer& coarse,RollingBuffer& fine,
             Point o,Point p,Stats& stats,Stats& near) {
    Point d{p[0]-o[0],p[1]-o[1],p[2]-o[2]};
    const double len=std::hypot(d[0],d[1],d[2]);
    if (!std::isfinite(len) || len<=cfg.blind) return;
    for (auto& v:d) v/=len;
    const double r=cfg.resolution,h=0.5*r;
    const auto outer=clip(coarse,o,d,p,len,cfg.range,r);
    if (outer.end<=cfg.blind) return;
    ++stats.rays;
    ++stats.simd_rays;
    const auto inner=clip(fine,o,d,p,len,cfg.range,h);
    const bool close=inner.end>cfg.blind;
    b.large[k]=outer;
    if (close) {
        b.small[k]=inner;
        ++near.rays;
        stats.handoffs+=inner.end<outer.end;
    }
    Point start;
    for (int a=0;a<3;++a) start[a]=o[a]+d[a]*cfg.blind;
    Index child=quantize(start,close ? h : r),parent;
    for (int a=0;a<3;++a) {
        const int step=(d[a]>0)-(d[a]<0);
        if (step<0 && start[a]==child[a]*(close ? h : r)) --child[a];
        parent[a]=close ? parentOf(child[a]) : child[a];
        b.dir.delta[a][k]=uint64_t(step)<<(11*a);
        const double inf=std::numeric_limits<double>::infinity();
        b.dir.stride[a][k]=step ? h/std::abs(d[a]) : inf;
        b.inner.cross[a][k]=step ? ((child[a]+(step>0))*h-o[a])/d[a] : inf;
        b.outer.cross[a][k]=step ? ((parent[a]+(step>0))*r-o[a])/d[a] : inf;
    }
    auto init=[&](Input& s,Index g,Box win,const Extent& e) {
        if (!inside(win,g)) return;
        s.lanes|=1u<<k;
        s.pos[k]=pack(g,win.lo);
        s.stop[k]=e.hit ? pack(e.target,win.lo) : UINT64_MAX;
        s.end[k]=e.end;
    };
    init(b.outer,parent,coarse.window(),outer);
    if (close) init(b.inner,child,fine.window(),inner);
}

using I=__m512i;
using D=__m512d;
using Mask=__mmask8;
PACKET_FN inline Mask inside8(I p,I upperBias) {
    const I v=_mm512_or_si512(p,_mm512_add_epi64(p,upperBias));
    return _mm512_testn_epi64_mask(v,_mm512_set1_epi64(guards));
}

struct Cursor {
    I pos,stop,offset,upperBias;
    D t,end,x,y,z,threshold;
    Mask live;
    PACKET_FN void load(const Input& in,const Trace& out,double begin,double minChord) {
        pos=_mm512_load_epi64(in.pos);
        stop=_mm512_load_epi64(in.stop);
        offset=_mm512_load_epi64(in.offset);
        upperBias=_mm512_set1_epi64(bias(out.win));
        t=_mm512_set1_pd(begin);
        threshold=_mm512_set1_pd(minChord);
        end=_mm512_load_pd(in.end);
        x=_mm512_load_pd(in.cross[0]);
        y=_mm512_load_pd(in.cross[1]);
        z=_mm512_load_pd(in.cross[2]);
        live=in.lanes & _mm512_cmpneq_epi64_mask(pos,stop);
    }
    PACKET_FN D next() const { return _mm512_min_pd(_mm512_min_pd(x,y),z); }
    PACKET_FN Mask emit(uint32_t* dst,D exit,Mask enabled) {
        const Mask write=enabled & _mm512_cmp_pd_mask(exit,t,_CMP_GT_OQ);
        const Mask q=_mm512_cmp_pd_mask(_mm512_sub_pd(exit,t),threshold,_CMP_GE_OQ);
        const I event=_mm512_mask_or_epi64(pos,q,pos,_mm512_set1_epi64(qualified));
        // 只 scatter 到本路私有轨迹，永不对共享地图 scatter。
        _mm512_mask_i64scatter_epi32(dst,write,offset,_mm512_cvtepi64_epi32(event),4);
        offset=_mm512_mask_add_epi64(offset,write,offset,_mm512_set1_epi64(1));
        return write;
    }
    template<bool coarse>
    PACKET_FN void advance(D exit,Mask moving,const Directions& dir) {
        const D eps=_mm512_mul_pd(_mm512_set1_pd(16*std::numeric_limits<double>::epsilon()),
                                  _mm512_max_pd(_mm512_set1_pd(1.),_mm512_abs_pd(exit)));
        const D limit=_mm512_add_pd(exit,eps);
        // 同时跨多个面时，合并三个整数增量后再检查新格所属窗口。
        D* const cross[3]={&x,&y,&z};
        for (int a=0;a<3;++a) {
            D& plane=*cross[a];
            const Mask move=moving & _mm512_cmp_pd_mask(plane,limit,_CMP_LE_OQ);
            D stride=_mm512_load_pd(dir.stride[a]);
            if constexpr (coarse) stride=_mm512_add_pd(stride,stride);
            plane=_mm512_mask_add_pd(plane,move,plane,stride);
            pos=_mm512_mask_add_epi64(pos,move,pos,_mm512_load_epi64(dir.delta[a]));
        }
        t=_mm512_mask_mov_pd(t,moving,exit);
        live&=inside8(pos,upperBias) & _mm512_cmpneq_epi64_mask(pos,stop);
    }
};

PACKET_FN void traverse(Batch& b,Trace& small,Trace& large,const Config& cfg,Stats& stats) {
    const double threshold=cfg.resolution*(cfg.observation_frames ? cfg.min_chord_fraction : 0.);
    Cursor child,parent;
    child.load(b.inner,small,cfg.blind,threshold*0.5);
    parent.load(b.outer,large,cfg.blind,threshold);
    size_t iterations=0,active=0;
    while (child.live) {
        ++iterations;
        active+=__builtin_popcount(child.live);
        const D next=child.next();
        child.emit(small.events.data(),_mm512_min_pd(next,child.end),child.live);
        child.live&=_mm512_cmp_pd_mask(next,child.end,_CMP_LT_OQ);
        const I prev=child.pos;
        child.advance<false>(next,child.live,b.dir);
        // 子格索引第 1 位翻转表示跨父面。父面时间按粗层自己的舍入顺序递推。
        const Mask crossed=_mm512_test_epi64_mask(_mm512_xor_si512(prev,child.pos),
                                                  _mm512_set1_epi64(2*axes));
        const D exit=parent.next();
        const Mask update=crossed & parent.live & _mm512_cmp_pd_mask(exit,child.end,_CMP_LT_OQ);
        stats.near_parent_passes+=__builtin_popcount(parent.emit(large.events.data(),exit,update));
        parent.advance<true>(exit,update,b.dir);
    }
    // 各路从保留的父格游标继续，含细窗末段和因并轴容差尚未结算的父格。
    Index lo=small.win.lo,hi=small.win.hi;
    for (int a=0;a<3;++a) { lo[a]/=2; hi[a]/=2; }
    const I shift=_mm512_set1_epi64(pack(lo,large.win.lo));
    const I upper=_mm512_set1_epi64(bias({lo,hi}));
    while (parent.live) {
        ++iterations;
        active+=__builtin_popcount(parent.live);
        const D exit=parent.next();
        const Mask write=parent.emit(large.events.data(),_mm512_min_pd(exit,parent.end),parent.live);
        stats.near_parent_passes+=__builtin_popcount(write & inside8(_mm512_sub_epi64(parent.pos,shift),upper));
        parent.live&=_mm512_cmp_pd_mask(exit,parent.end,_CMP_LT_OQ);
        parent.advance<true>(exit,parent.live,b.dir);
    }
    stats.simd_slots+=iterations*Width;
    stats.simd_active+=active;
    _mm512_store_epi64(b.inner.offset,child.offset);
    _mm512_store_epi64(b.outer.offset,parent.offset);
}
} // namespace

PACKET_FN void RollingBuffer::stageTrace(const uint32_t* events,size_t count,Stats& stats) {
    stats.visits+=count;
    uint32_t last=UINT32_MAX;
    VoteTile* tile=nullptr;
    for (size_t j=0;j<count;++j) {
        const uint32_t event=events[j];
        const uint32_t block=event&tileMask;
        if (last!=block) {
            ++stats.block_runs;
            last=block;
            const Index local{int(block&1008),int((block>>11)&1008),int((block>>22)&1008)};
            const Index g{local[0]+win.lo[0],local[1]+win.lo[1],local[2]+win.lo[2]};
            const auto key=relative(g);
            tile=staging[key];
            if (!tile) tile=&activateVotes(key,g);
        }
        const int i=_pext_u32(event,cellMask);
        auto& word=tile->cells[i];
        if (!word) tile->mark(i);
        word+=!(word&Hit);
        word|=Passed | (event&qualified ? Qualified : 0u);
    }
}

void castSimd(RollingBuffer& coarse,RollingBuffer& fine,const Config& cfg,Point o,
              const std::vector<Point>& cloud,Stats& stats,Stats& near) {
    if (cloud.empty()) return;
    Trace small(fine.window()),large(coarse.window());
    stats.scratch_bytes+=(small.events.capacity()+large.events.capacity())*sizeof(uint32_t)+sizeof(Batch);
    for (size_t base=0;base<cloud.size();base+=Width) {
        Batch b;
        const auto n=std::min<size_t>(Width,cloud.size()-base);
        for (size_t k=0;k<n;++k) {
            b.inner.offset[k]=k*small.size;
            b.outer.offset[k]=k*large.size;
            prepare(b,k,cfg,coarse,fine,o,cloud[base+k],stats,near);
        }
        ++stats.simd_packets;
        traverse(b,small,large,cfg,stats);
        for (size_t k=0;k<n;++k) {
            const auto& p=cloud[base+k];
            if (b.large[k].hit) { coarse.stageHit(b.large[k].target,p,0,stats); ++stats.hits; }
            if (b.small[k].hit) { fine.stageHit(b.small[k].target,p,0,near); ++near.hits; }
            const auto a=k*small.size,c=k*large.size;
            fine.stageTrace(small.events.data()+a,b.inner.offset[k]-a,near);
            coarse.stageTrace(large.events.data()+c,b.outer.offset[k]-c,stats);
        }
    }
}
} // namespace mapping
#else
namespace mapping {
bool simdAvailable() { return false; }
void castSimd(RollingBuffer&,RollingBuffer&,const Config&,Point,const std::vector<Point>&,Stats&,Stats&) {
    throw std::logic_error("SIMD disabled");
}
} // namespace mapping
#endif
