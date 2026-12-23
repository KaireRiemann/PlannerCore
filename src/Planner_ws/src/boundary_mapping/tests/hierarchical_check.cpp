#include "local_probability_map/raycast.hpp"
#include <iostream>
#include <random>
#include <stdexcept>

using namespace mapping;

namespace {
void check(bool ok,const char* what) {
    if (!ok) throw std::runtime_error(what);
}

void compare(const RollingBuffer& ref,const RollingBuffer& actual,const Stats& a,const Stats& b,
             bool single) {
    const auto& old=*ref.observations().frame();
    const auto& now=*actual.observations().frame();
    size_t n=0,m=0;
    old.forEachObserved([&](Index g,Evidence u){
        ++n;
        auto v=now.direct(g);
        check(u.hit==v.hit && u.crossed==v.crossed && u.qualified==v.qualified &&
              u.before==v.before,"different evidence");
        check(ref.logOdds(g)==actual.logOdds(g),"different posterior");
    });
    now.forEachObserved([&](Index,Evidence){ ++m; });
    check(n==m,"additional observations");
    check(!single || m==b.visits,"duplicate vote from one ray");
    check(a.visits==b.visits && a.hits==b.hits && a.rays==b.rays && a.counted==b.counted &&
          a.fused==b.fused && a.transitions==b.transitions,"different counters");
    check(old.hits().size()==now.hits().size(),"different endpoints");
    for (size_t i=0;i<old.hits().size();++i) {
        check(old.hits()[i].endpoint==now.hits()[i].endpoint &&
              old.hits()[i].previous_log_odds==now.hits()[i].previous_log_odds,"hit sample");
    }
}

struct Pair {
    Config c,f;
    RollingBuffer a,b,x,y;
    size_t tests=0;
    bool packets=false;
    explicit Pair(Config cfg):c(cfg),f(cfg),a(c),b(c),x(fine()),y(f) {
        for (auto g:{&a,&b}) g->bind({{-32,-32,-16},{48,48,32}});
        for (auto g:{&x,&y}) g->bind({{-16,-16,-16},{32,32,32}});
    }
    Config fine() {
        f.resolution*=0.5;
        f.blocks={3,3,3};
        return f;
    }
    Stats frame(Point o,const std::vector<Point>& cloud) {
        ++tests;
        Stats s,t,u,v;
        for (auto g:{&a,&b,&x,&y}) g->beginFrame(o,tests);
        if (packets) {
            Config base=c;
            base.ray_updates=RayUpdates::Block;
            castScan(a,x,base,o,cloud,s,u);
            castScan(b,y,c,o,cloud,t,v);
            check(s.near_parent_passes==t.near_parent_passes && s.handoffs==t.handoffs,"handoffs");
            check(t.simd_packets==(simdAvailable() ? (cloud.size()+7)/8 : 0),"SIMD dispatch");
        } else for (auto p:cloud) {
            raycast(a,c,o,p,s);
            raycast(x,f,o,p,u);
            raycastHierarchical(b,y,c,o,p,t,v);
        }
        a.flush(s,false); b.flush(t,false);
        x.flush(u,false); y.flush(v,false);
        try {
            compare(a,b,s,t,cloud.size()==1);
            compare(x,y,u,v,cloud.size()==1);
        } catch (...) {
            std::cerr.precision(17);
            std::cerr<<"case "<<tests<<" resolution "<<c.resolution<<" blind "<<c.blind;
            for (auto p:{o,cloud.front()}) std::cerr<<" ("<<p[0]<<","<<p[1]<<","<<p[2]<<")";
            std::cerr<<" visits "<<s.visits<<"/"<<t.visits<<" fine "<<u.visits<<"/"<<v.visits<<"\n";
            throw;
        }
        return t;
    }
};
}

void simdEdges() {
    std::mt19937 rng(98419);
    for (double r:{0.25,0.2}) for (double blind:{0.,0.2,2.5}) {
        Config cfg;
        cfg.ray_updates=RayUpdates::Simd;
        cfg.observation_frames=1;
        cfg.resolution=r;
        cfg.blind=blind;
        cfg.range=48*r;
        Pair group(cfg);
        group.packets=true;
        // 一路单独启用。正负轴、棱角、窗面前后一个浮点步长。
        std::vector<Point> rays;
        for (int dx=-1;dx<=1;++dx) for (int dy=-1;dy<=1;++dy)
        for (int dz=-1;dz<=1;++dz) for (double k:{0.5,8.,16.,32.,48.,64.}) {
            Point p{dx*k*r,dy*k*r,dz*k*r};
            for (double x:{p[0],std::nextafter(p[0],-INFINITY),std::nextafter(p[0],INFINITY)}) {
                p[0]=x;
                group.frame({0,0,0},{p});
                rays.push_back(p);
            }
        }
        // 随机打乱长短射线，覆盖所有尾包宽度、同格写入与边角跨块。
        for (int n=1;n<=32;++n) {
            std::shuffle(rays.begin(),rays.end(),rng);
            std::vector<Point> cloud(rays.begin(),rays.begin()+n);
            group.frame({0,0,0},cloud);
            group.frame({7.5*r,0.5*r,0},cloud);
            group.frame({0,0,0},std::vector<Point>(n,Point{64*r,64*r,64*r}));
        }
    }
    std::cout<<"3492 packet edge cases passed, vector path "<<simdAvailable()<<"\n";
}

int main() {
    simdEdges();
    Config cfg;
    cfg.observation_frames=1;
    cfg.blind=0;
    cfg.range=12;
    Pair fixed(cfg);
    // 一个完整父格内的两条短子段，合并后才达到 0.125 m 的长度阈值。
    auto s=fixed.frame({0.05,0.15,0},{{0.24,0.34,0}});
    check(s.near_parent_passes==1 && s.visits==2 &&
          fixed.b.observations().frame()->direct({0,0,0}).qualified,"parent chord");
    s=fixed.frame({0,0,0},{{0.24,0,0}});
    check(!s.near_parent_passes && s.visits==1,"hit suppresses entire parent");
    s=fixed.frame({0,0,0},{{6,0,0}});
    check(s.handoffs==1 && s.near_parent_passes==16 && s.visits==25,"handoff");
    s=fixed.frame({0,0,0},{{6,0,0},{6,0,0},{1,0,0}});
    check(s.near_parent_passes==36 && s.visits==55,"per-ray identity");
    fixed.frame({0,0,0},{{0,0,0},{NAN,1,1},{INFINITY,0,0}});
    std::mt19937 rng(7897);
    size_t total=fixed.tests;
    for (double r:{0.25,0.2}) for (double blind:{0.,0.2,2.5}) {
        cfg.resolution=r;
        cfg.blind=blind;
        cfg.range=48*r;
        Pair group(cfg);
        for (int dx=-1;dx<=1;++dx) for (int dy=-1;dy<=1;++dy)
        for (int dz=-1;dz<=1;++dz) {
            for (double q:{0.,0.5,1.,7.5}) for (double k:{0.5,1.,8.,16.,24.,32.,48.,64.}) {
                Point o{q*r,q*r,q*r},p{dx*k*r,dy*k*r,dz*k*r};
                group.frame(o,{p});
                p[0]=std::nextafter(p[0],-INFINITY);
                group.frame(o,{p});
                p[0]=std::nextafter(dx*k*r,INFINITY);
                group.frame(o,{p});
            }
        }
        for (int i=0;i<3000;++i) {
            Point o{},p{};
            for (int a=0;a<3;++a) {
                o[a]=r*std::uniform_real_distribution<double>(0.,8.)(rng);
                p[a]=r*std::uniform_real_distribution<double>(-60.,60.)(rng);
            }
            group.frame(o,{p});
        }
        total+=group.tests;
    }
    std::cout<<total<<" paired frames passed\n";
}
