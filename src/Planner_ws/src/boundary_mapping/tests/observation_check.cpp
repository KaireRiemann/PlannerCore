#include "map_manager/map_manager.hpp"
#include <iostream>
#include <random>
#include <set>
using namespace mapping;

static void require(bool ok,const char* message) {
    if (!ok) throw std::runtime_error(message);
}

static void visibility() {
    Config c;
    c.resolution=1; c.blind=0.25; c.range=6; c.observation_frames=3;
    Mapper m(c,":memory:","visibility");
    Point o{0.5,0.5,0.5},end{2.25,0.5,0.5},far{10,0.5,0.5};
    const auto& obs=m.observations();
    require(!obs.frame(),"empty history");
    m.integrate(o,{o,{0.75,0.5,0.5},{NAN,0,0},end,end},100);
    auto f=obs.frame();
    require(f->id()==1 && f->stampNs()==100 && f->origin()==o,"metadata");
    require(f->hits().size()==1 && f->hits()[0].endpoint==end,"representative endpoint");
    require(f->visibility({0,0,0})==Visibility::Grazed,"blind clipped short chord");
    require(f->visibility({1,0,0})==Visibility::Traversed,"valid pass");
    require(f->visibility({2,0,0})==Visibility::Hit && !f->shadowsBuilt(),"lazy shadow");
    require(f->visibility({3,0,0})==Visibility::Occluded,"actual occlusion");
    require(f->visibility({3,1,0})==Visibility::Unobserved,"off beam");
    require(f->visibility({7,0,0})==Visibility::Unobserved,"beyond range");
    require(f->visibility({-100,0,0})==Visibility::Outside,"outside");
    std::set<Index> shadow;
    f->forEachOccluded([&](Index g){ shadow.insert(g); });
    require(shadow==std::set<Index>{{3,0,0},{4,0,0},{5,0,0},{6,0,0}},"shadow extent");
    require(m.historical({3,0,0})==State::Unknown && m.logOdds({3,0,0})==0,"shadow only");
    for (auto cloud:{std::vector<Point>{far,end},std::vector<Point>{end,far}}) {
        m.integrate(o,cloud,obs.size()*100+100);
        auto a=obs.frame();
        auto mixed=a->direct({2,0,0});
        require(mixed.hit && mixed.crossed && mixed.qualified && !mixed.clearVote(),"mixed votes");
        require(mixed.before==State::Occupied && a->hits()[0].previous_log_odds>0,"causal prior");
        require(a->visibility({3,0,0})==Visibility::Traversed,"pass before shadow");
        require(a->visibility({6,0,0})==Visibility::Traversed && a->hits().size()==1,"range cap no hit");
    }
    auto votes=obs.votes({2,0,0});
    require(votes.hits==3 && votes.mixed==2 && votes.last_hit_ns==300 && !votes.clear,"one vote per frame");
    m.integrate(o,{},400);
    require(obs.size()==3 && !obs.frame(3) && obs.frame(2)->id()==2,"bounded ring");
    require(obs.frame()->visibility({3,0,0})==Visibility::Unobserved,"no stale shadow");
    require(obs.votes({2,0,0}).hits==2,"vote expiry");
    m.integrate(o,{{-1.5,0.5,0.5}},500);
    require(obs.frame()->visibility({-3,0,0})==Visibility::Occluded,"negative ray");
    m.integrate(o,{{0.5,2.5,0.5}},600);
    require(obs.frame()->visibility({-3,0,0})==Visibility::Unobserved,"shadow reset");
    m.integrate(o,{{0.5,2.5,0.5}},700);
    m.integrate(o,{{0.5,2.5,0.5}},800);
    require(obs.frame()->visibility({-3,0,0})==Visibility::Unobserved,"shadow slot reuse");
}

static void saturation() {
    Config c;
    c.observation_frames=2;
    Mapper m(c,":memory:","saturation");
    Point o{0.125,0.125,2.125},p{10.125,0.125,2.125};
    Index g{12,0,8};
    m.integrate(o,std::vector<Point>(10,p),10);
    auto s=m.integrate(o,{p},20);
    require(s.fused==0 && s.counted==0 && s.written.voxels==0,"saturated skip");
    auto& obs=m.observations();
    auto v=obs.frame()->direct(g);
    require(v.before==State::Free && v.clearVote() && !v.hit,"saturated free observation");
    m.integrate(o,{{3.125,0.125,2.125}},30);
    require(obs.frame()->hits()[0].previous_log_odds==c.model.low,"pre-hit saturated odds");
    require(m.local(g)==State::Free && obs.frame()->direct(g).hit,"hit without state change");
    require(obs.votes(g).last_clear_ns==20 && obs.votes(g).hits==1,"time summary");
    m.integrate({20.125,0.125,2.125},{},40);
    require(obs.frame()->visibility(g)==Visibility::Outside && obs.frame(1)->direct(g).hit,"old window valid");
    require(!obs.frame()->direct({92,0,8}).observed(),"ring address alias");
    auto ret=m.integrate(o,{},50);
    require(ret.restored && m.local(g)==State::Free && !obs.frame()->direct(g).observed(),"restore not observation");
    require(!obs.votes(g).hits,"expired");
}

// 细格跨边界时检查世界格不变性、冷启动与父格冲突，外部粗层始终独立。
static void nested() {
    Config c;
    c.blind=0;
    c.fine_grid=true;
    Mapper m(c,":memory:","nested");
    const auto& fine=*m.fineMap();
    auto& buf=fine.grid();
    Point o{0.0625,0.0625,2.0625},a{2.0625,0.0625,2.0625},b{2.1875,0.0625,2.0625};
    m.integrate(o,{a,b},1);
    auto parent=m.grid(a),child=buf.grid(a);
    require(parent==m.grid(b) && child!=buf.grid(b),"aligned children");
    require(m.local(parent)==State::Occupied && fine.local(child)==State::Unknown,"independent resolution");
    require(m.layers(parent).strict()==State::Occupied,"coarse occupancy cannot be cleared");
    auto moved=m.integrate({2.1,0.0625,2.0625},{},2);
    require(moved.fine_shifted && !moved.shifted && buf.logOdds(child)==c.model.hit,"overlap no replay");
    m.integrate(o,{a},3);
    require(m.layers(parent).occupied==1 && buf.logOdds(child)==2*c.model.hit,"one new update");
    auto prior=m.logOdds(parent);
    m.integrate({-2.1,0.0625,2.0625},{},4);
    require(!buf.contains(child) && m.logOdds(parent)==prior && !m.layers(parent).refined,"slide out no promotion");
    m.integrate(o,{},5);
    require(m.local(parent)==State::Occupied && buf.logOdds(child)==0,"cold slide-in no broadcast");
    require(!buf.observations().frame()->direct(child).observed(),"cold frame");
    m.integrate(o,{{8.0625,0.0625,2.0625}},6);
    require(buf.observations().frame()->hits().empty() && buf.logOdds(child)<0,"clipped fine clears");
    require(m.observations().frame()->hits().size()==1,"outer endpoint retained");

    // 先在一个子格命中，再让背景射线只穿过同父格的另一个子格。
    Point above{0.0625,0.1875,2.0625},back{6.0625,0.1875,2.0625};
    m.integrate(o,{a,a},7);
    m.integrate(above,std::vector<Point>(16,back),8);
    auto risk=m.layers(parent);
    require(risk.coarse==State::Free && risk.occupied==1 && risk.strict()==State::Occupied,"fine veto");
    require(m.historical(parent)==State::Free,"no feedback");
    m.integrate({-0.1,0.0625,2.0625},{{-1.1,0.0625,2.0625},{-1.1,0.0625,2.0625}},9);
    require(m.layers({-5,0,8}).occupied==1,"negative parent");
}

static void isolation() {
    Config c;
    c.observation_frames=0;
    Mapper base(c,":memory:","base");
    c.observation_frames=4; c.fine_grid=true;
    Mapper both(c,":memory:","both");
    std::mt19937 gen(123);
    std::uniform_real_distribution<double> d(-6,6);
    for (int k=0;k<14;++k) {
        Point o{d(gen),d(gen),d(gen)};
        std::vector<Point> scan;
        for (int j=0;j<80;++j) scan.push_back({o[0]+d(gen),o[1]+d(gen),o[2]+d(gen)});
        auto x=base.integrate(o,scan,k+1),y=both.integrate(o,scan,k+1);
        require(x.visits==y.visits && x.fused==y.fused && x.written.voxels==y.written.voxels,"coarse stats");
        const auto& fine=*both.fineMap();
        const auto& fb=fine.grid();
        auto w=both.window(),fw=fb.window();
        for (int i=0;i<3;++i) require(2*w.lo[i]<=fw.lo[i] && 2*w.hi[i]>=fw.hi[i],"nested bounds");
        for (int i=w.lo[0];i<w.hi[0];++i)
        for (int j=w.lo[1];j<w.hi[1];++j)
        for (int z=w.lo[2];z<w.hi[2];++z)
            require(base.logOdds({i,j,z})==both.logOdds({i,j,z}),"coarse invariant");
        require(!base.observations().frame() && !base.fineMap(),"disabled");
        require(fb.observations().frame()->stampNs()==uint64_t(k+1),"fine stamp");
    }
}

int main() {
    visibility();
    saturation();
    nested();
    isolation();
    std::cout<<"PASS: observations, occlusion, saturation, ring, nested grids and isolation\n";
}
