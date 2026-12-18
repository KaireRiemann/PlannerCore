#include "map_manager/map_manager.hpp"
#include "local_probability_map/raycast.hpp"
#include <iostream>
#include <random>
#include <tuple>
using namespace mapping;

namespace {
void check(bool value,const char* what) {
    if (!value) throw std::runtime_error(what);
}
void compare(const ObservationManager& a,const ObservationManager& b,size_t pass_cells) {
    check(a.size()==b.size(),"ring size");
    if (!a.frame()) return;
    const auto& x=*a.frame();
    const auto& y=*b.frame();
    check(x.stampNs()==y.stampNs() && x.id()==y.id() && x.window().lo==y.window().lo,"frame");
    check(x.hits().size()==y.hits().size(),"hit samples");
    for (size_t i=0;i<x.hits().size();++i) {
        check(x.hits()[i].endpoint==y.hits()[i].endpoint &&
              x.hits()[i].previous_log_odds==y.hits()[i].previous_log_odds,"first endpoint");
    }
    size_t n=0,m=0,passes=0;
    x.forEachObserved([&](Index g,Evidence e) {
        const auto f=y.direct(g);
        check(std::tie(e.hit,e.crossed,e.qualified,e.before)==
              std::tie(f.hit,f.crossed,f.qualified,f.before),"direct evidence");
        ++n;
        passes+=e.crossed;
        const auto u=a.votes(g),v=b.votes(g);
        check(std::tie(u.covered,u.hits,u.mixed,u.clear,u.grazed,u.last_hit_ns,u.last_clear_ns)==
              std::tie(v.covered,v.hits,v.mixed,v.clear,v.grazed,v.last_hit_ns,v.last_clear_ns),"votes");
    });
    y.forEachObserved([&](Index,Evidence) { ++m; });
    check(n==m && passes==pass_cells,"unique pass cells");
    std::vector<Index> left,right;
    x.forEachOccluded([&](Index g){ left.push_back(g); });
    y.forEachOccluded([&](Index g){ right.push_back(g); });
    check(left==right,"occlusion witnesses");
}

Config configure(RayUpdates mode,size_t depth,double fraction) {
    Config c;
    c.blocks={3,3,3};
    c.fine_grid=true;
    c.blind=0;
    c.range=6;
    c.observation_frames=depth;
    c.min_chord_fraction=fraction;
    c.ray_updates=mode;
    return c;
}
struct Pair {
    Mapper a,b;
    uint64_t time=0;
    Pair(RayUpdates mode,size_t depth,double fraction)
        :a(configure(mode==RayUpdates::Simd ? RayUpdates::Block : RayUpdates::Direct,depth,fraction),":memory:","direct"),
         b(configure(mode,depth,fraction),":memory:","batch") {}
    Stats frame(Point o,const std::vector<Point>& cloud) {
        auto s=a.integrate(o,cloud,++time);
        auto t=b.integrate(o,cloud,time);
        check(s.visits==t.visits && s.counted==t.counted && s.fused==t.fused &&
              s.fine_visits==t.fine_visits && s.fine_counted==t.fine_counted &&
              s.fine_fused==t.fine_fused && s.transitions==t.transitions &&
              s.written.voxels==t.written.voxels && s.restored==t.restored &&
              s.hits==t.hits && s.fine_hits==t.fine_hits && s.rays==t.rays &&
              s.near_parent_passes==t.near_parent_passes && s.handoffs==t.handoffs,"counters");
        check(t.sorted_rays==(b.config().ray_updates==RayUpdates::Sorted ? cloud.size() : 0),"sort");
        if (b.config().ray_updates==RayUpdates::Simd) {
            check(s.pass_cells==t.pass_cells && s.fine_pass_cells==t.fine_pass_cells,"coverage");
            if (simdAvailable()) {
                check(t.simd_packets==(cloud.size()+7)/8 && t.simd_rays==t.rays,"packet dispatch");
                check(t.simd_active<=t.simd_slots && t.block_runs<=t.visits+t.fine_visits,"packet stats");
            } else check(!t.simd_packets && !t.block_runs,"block fallback");
        }
        const auto& x=a.fineMap()->grid();
        const auto& y=b.fineMap()->grid();
        compare(a.observations(),b.observations(),t.pass_cells);
        compare(x.observations(),y.observations(),t.fine_pass_cells);
        auto odds=[](const auto& ref,const auto& actual) {
            auto w=ref.window();
            for (int z=w.lo[2];z<w.hi[2];++z)
            for (int y=w.lo[1];y<w.hi[1];++y)
            for (int x=w.lo[0];x<w.hi[0];++x)
                check(ref.logOdds({x,y,z})==actual.logOdds({x,y,z}),"log odds");
        };
        odds(a,b);
        odds(x,y);
        return t;
    }
};

void targeted(RayUpdates mode) {
    Pair pair(mode,4,0.5);
    Point o{0.125,0.125,0.125},through{10,0.125,0.125},graze{2.125,1.625,0.125};
    Point first{0.255,0.235,0.125},other{0.35,0.14,0.125};
    Index g{1,0,0};
    const auto& obs=pair.b.observations();
    pair.frame(o,std::vector<Point>(10,through));
    pair.frame(o,std::vector<Point>(12,graze));
    auto e=obs.frame()->direct(g);
    check(e.crossed && !e.qualified && e.before==State::Free,"short passes cannot be summed");
    auto s=pair.frame(o,{graze,through,through,through});
    check(obs.frame()->direct(g).clearVote(),"grazed upgraded to clear");
    if (mode==RayUpdates::Saturated || mode==RayUpdates::Sorted) check(s.fast_skips && s.fine_fast_skips,"saturated shortcut");
    pair.frame(o,{through,through,first,other,through});
    e=obs.frame()->direct(g);
    check(e.hit && e.crossed && e.qualified && !e.clearVote() &&
          obs.frame()->hits().front().endpoint==first,"hit after saturation");
    pair.frame(o,{through,other,through,first,through});
    pair.frame(o,{o,{NAN,1,0},{0,INFINITY,0},{-2,-2,-2},{4,4,4}});
    pair.frame(o,{});
    pair.frame(o,std::vector<Point>(65540,{0.625,0.125,0.125}));
    pair.frame(o,std::vector<Point>(65540,{0.625,0.125,0.125}));
}
void moving(RayUpdates mode,size_t depth,double fraction) {
    Pair pair(mode,depth,fraction);
    std::mt19937 rng(123);
    std::uniform_real_distribution<double> u(-6,6);
    for (double x:{0.,1.9,2.,4.,-0.1,-5.,-13.,0.}) {
        Point o{x,0.5*x,-0.125};
        std::vector<Point> cloud;
        for (int i=0;i<240;++i) {
            Point p{o[0]+u(rng),o[1]+u(rng),o[2]+u(rng)};
            cloud.insert(cloud.end(),i%7+1,p);
        }
        std::shuffle(cloud.begin(),cloud.end(),rng);
        pair.frame(o,cloud);
    }
}
} // namespace

int main() {
    for (auto mode:{RayUpdates::Block,RayUpdates::Saturated,RayUpdates::Sorted,RayUpdates::Simd}) {
        targeted(mode);
        moving(mode,4,0.);
        moving(mode,4,1.);
        moving(mode,0,0.5);
    }
    std::cout<<"132 scan pairs passed\n";
}
