#include "map_manager/map_manager.hpp"
#include <iostream>
using namespace mapping;
void check(bool ok,const char* what) { if (!ok) throw std::runtime_error(what); }

// 同一条视线上模拟稀疏回波、穿过原位置的背景射线和短时遮挡。
// 这里只测试证据响应，不能由此判断传感器实际能否探测到目标。
void checkEvidence() {
    const Point origin{0.125,0.125,2.125},hit{3.125,0.125,2.125},background{6.125,0.125,2.125};
    const Index cell{12,0,8};
    Mapper sparse(Config{},":memory:","sparse");
    for (int i=0;i<10;++i) {
        sparse.integrate(origin,{hit});
        check(sparse.local(cell)!=State::Occupied,"isolated return with intervening misses");
        for (int j=0;j<3;++j) sparse.integrate(origin,{background});
    }
    Mapper repeated(Config{},":memory:","repeated");
    repeated.integrate(origin,{background,hit,hit,background});
    check(repeated.historical(cell)==State::Occupied,"same-scan hits win over misses");
    Mapper moving(Config{},":memory:","moving");
    for (int i=0;i<8;++i) moving.integrate(origin,{background});
    check(moving.logOdds(cell)==-2.f,"saturated free");
    for (int i=1;i<=5;++i) {
        moving.integrate(origin,{hit});
        check((moving.local(cell)==State::Occupied)==(i==5),"appearance after free");
    }
    for (int i=0;i<4;++i) moving.integrate(origin,{hit});
    for (int i=0;i<20;++i) moving.integrate(origin,{{1.125,0.125,2.125}});
    check(moving.logOdds(cell)==3.f,"occlusion must not count as free");
    for (int i=1;i<=13;++i) {
        moving.integrate(origin,{background});
        check(moving.local(cell)==(i<8 ? State::Occupied : i<13 ? State::Unknown : State::Free),
              "local disappearance");
        check(moving.historical(cell)==(i<13 ? State::Occupied : State::Free),"history disappearance");
    }
}
int main() {
    checkEvidence();
    Config cfg;
    cfg.resolution=1; cfg.blind=0; cfg.range=6;
    cfg.blocks={3,3,3};
    Point origin{0.5,0.5,0.5};
    Mapper map(cfg,":memory:","unit");
    const auto& db=map.historyMap();
    Index wall{3,0,0};
    Point echo{3.5,0.5,0.5};
    auto first=map.integrate(origin,{echo});
    check(first.visits==4 && first.hits==1 && !first.written.voxels,"one weak hit");
    auto second=map.integrate(origin,{echo});
    check(second.written.voxels==4 && db.at(wall)==State::Occupied,"confirmed hit");
    check(map.local({2,0,0})==State::Free && db.at({4,0,0})==State::Unknown,"ray not through wall");
    auto retained=map.logOdds(wall);
    map.integrate({17.5,0.5,0.5},{});
    check(map.logOdds(wall)==retained,"overlap changed odds");
    map.integrate({96.5,0.5,0.5},{});
    check(!map.contains(wall) && db.at(wall)==State::Occupied,"eviction erased history");
    check(map.integrate(origin,{}).restored==4 && map.local(wall)==State::Occupied,"revisit");
    Point far{30.5,0.5,0.5};
    auto pass=map.integrate(origin,{far});
    check(pass.hits==0 && map.local(wall)==State::Unknown && db.at(wall)==State::Occupied,"uncertain");
    for (int i=0;i<8;++i) map.integrate(origin,{far});
    check(db.at(wall)==State::Free && db.at({6,0,0})==State::Free &&
          db.at({7,0,0})==State::Unknown,"clearing and range clip");
    Mapper diag(cfg,":memory:","diag");
    auto st=diag.integrate(origin,{{-2.5,-2.5,-2.5},{-2.5,-2.5,-2.5},origin,{NAN,2,1}});
    check(st.rays==2 && st.visits==8 && diag.local({-1,-1,-1})==State::Free &&
          diag.local({-1,-1,0})==State::Unknown,"corner tie");
    check(diag.local({-3,-3,-3})==State::Occupied,"negative endpoint");
    cfg.blocks={1,1,1}; cfg.blind=1;
    Mapper clipped(cfg,":memory:","clip");
    auto ct=clipped.integrate({13.5,0.5,0.5},{{18,0.5,0.5},{18,0.5,0.5}});
    check(ct.hits==0 && ct.visits==4 && clipped.local({15,0,0})==State::Free &&
          clipped.local({13,0,0})==State::Unknown,"window and blind clip");
    Mapper edge(cfg,":memory:","edge");
    auto e=edge.integrate({10,1,1},{{6,1,1},{6,1,1},{9.5,1,1}});
    check(e.visits==6 && edge.local({9,1,1})==State::Unknown &&
          edge.local({6,1,1})==State::Occupied && edge.local({8,1,1})==State::Free,"exact plane");
    std::cout<<"PASS: DDA, hit/miss, eviction, overlap, prior, clearing, clipping, ties\n";
}
