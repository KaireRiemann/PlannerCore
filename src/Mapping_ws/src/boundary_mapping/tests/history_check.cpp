#include "global_history_map/history_storage.hpp"
#include "local_probability_map/probability_update.hpp"
#include <filesystem>
#include <iostream>
#include <map>
#include <random>
#include <set>
#include <stdexcept>
#include <unistd.h>

using namespace history;
using S=State;
using Grid=std::map<Index,S>;
using Faces=std::set<std::pair<Index,int>>;
constexpr auto U=S::Unknown, F=S::Free, O=S::Occupied;
std::mt19937 rng(42);
void require(bool b) { if (!b) throw std::runtime_error("comparison failed"); }

void testCodec() {
    Tile t{};
    auto test=[&](const char* label) {
        auto data=pack(t);
        auto restored=unpack(data);
        for (int i=0;i<256;++i) for (int z=0;z<16;++z)
            require(t[i].get(z)==restored[i].get(z));
        if (label) std::cout<<label<<" "<<data.size()<<" B\n";
    };
    test("unknown (omitted on disk)");
    t[111].set(4,F);
    test("single free voxel");
    require(pack(t).size()==5 && pack(t)[0]==0);
    for (auto& c:t) c.free=0xffff;
    test("free");
    for (auto& c:t) for (int z=5;z<=10;++z) c.set(z,O);
    test("horizontal thick wall");
    for (int i=0;i<256;++i) for (int z=0;z<16;++z)
        t[i].set(z,(i%16>=5 && i%16<=10) ? O : F);
    test("vertical thick wall");
    for (int i=0;i<256;++i) for (int z=0;z<16;++z)
        t[i].set(z,(i%16+i/16+z)%2 ? F : U);
    test("checkerboard");
    for (int pass=0;pass<100;++pass) {
        for (auto& c:t) for (int z=0;z<16;++z) c.set(z,S(rng()%3));
        test(pass ? nullptr : "random");
    }
    for (int pass=0;pass<100;++pass) {
        t={};
        for (int i=0;i<80;++i) t[rng()%256].set(rng()%16,S(rng()%3));
        test(nullptr);
    }
    bool bad=false;
    try { unpack({0,4,0,4,0}); } catch (const std::runtime_error&) { bad=true; }
    require(bad);
}
bool inside(Index p,Box b) {
    for (int i=0;i<3;++i) if (p[i]<b.lo[i] || p[i]>=b.hi[i]) return false;
    return true;
}
void testShift() {
    Box a{{-3,-4,-5},{4,4,4}};
    for (int i=0;i<100;++i) {
        Box b=a;
        if (i) for (int j=0;j<3;++j) {
            int s=int(rng()%17)-8;
            b.lo[j]+=s; b.hi[j]+=s;
        }
        auto diff=slide(a,b);
        auto count=[](Index p,const auto& parts) {
            int n=0;
            for (Box box:parts) n+=inside(p,box);
            return n;
        };
        for (int x=-14;x<=14;++x) for (int y=-14;y<=14;++y)
        for (int z=-14;z<=14;++z) {
            Index p{x,y,z};
            require(count(p,diff.incoming)==(inside(p,b)&&!inside(p,a)));
            require(count(p,diff.outgoing)==(inside(p,a)&&!inside(p,b)));
        }
    }
}
void compare(const History& h,const Grid& truth,Box box) {
    Grid restored;
    for (auto run:h.known(box)) {
        require(run.value!=U);
        for (Index p=run.begin;p[2]<run.end_z;++p[2])
            require(inside(p,box) && restored.emplace(p,run.value).second);
    }
    Grid wanted;
    Faces expected,actual;
    for (auto [p,s]:truth) {
        if (inside(p,box)) wanted[p]=s;
        if (s!=F) continue;
        for (int d=0;d<6;++d) {
            Index n=p; n[d/2]+=d%2 ? 1 : -1;
            if (!truth.count(n)) expected.emplace(p,d);
        }
    }
    require(wanted==restored);
    std::optional<Block> cursor;
    for (;;) {
        auto page=h.pending(cursor,5);
        if (page.empty()) break;
        for (auto [b,n]:page) {
            require(!cursor || b>*cursor);
            cursor=b;
            auto faces=h.candidates(b);
            require(n==int(faces.size()));
            for (const auto& c:faces)
                require(actual.emplace(c.face.g,c.face.dir).second);
        }
    }
    require(actual==expected);
}
void testHistory(const std::string& path) {
    const std::string id="test/epoch1/world/origin0/floor/r0.1";
    Grid truth;
    Box all{{-40,-40,-40},{40,40,40}};
    auto batch=[&](const std::vector<Delta>& deltas) {
        {
            History h(path,id);
            h.commit(deltas);
            auto repeated=h.commit(deltas);
            require(!repeated.voxels && !repeated.columns && !repeated.rows_written);
        }
        for (auto d:deltas) {
            if (d.value==U) truth.erase(d.g); else truth[d.g]=d.value;
        }
        History reopened(path,id);
        compare(reopened,truth,all);
        if (!deltas.empty()) require(reopened.at(deltas.back().g)==deltas.back().value);
    };
    require(blockOf({-17,-16,-1})==Block{-2,-1,-1});
    Index a{15,-17,-1};
    batch({{a,F}});
    { History h(path,id); require(h.attempted({a,1},120) && h.attempted({a,5},500)); }
    batch({{{16,-17,-1},O}});
    {
        History h(path,id);
        int tries=0;
        for (const auto& item:h.candidates(blockOf(a))) {
            tries+=item.attempts;
            if (item.face.dir==5) require(item.retry_at==500 && item.attempts==1);
        }
        require(tries==1 && !h.attempted({a,1},777));
    }
    batch({{{15,-17,0},F}});
    batch({{{16,-17,-1},U},{{15,-17,0},U}});
    { History h(path,id); for (auto c:h.candidates(blockOf(a))) require(!c.attempts); }
    batch({{a,U}});
    std::vector<Delta> fill;
    for (int x=0;x<16;++x) for (int y=0;y<16;++y)
    for (int z=-16;z<16;++z) fill.push_back({{x,y,z},F});
    batch(fill);
    { History h(path,id); compare(h,truth,{{3,3,-7},{8,8,11}}); }
    for (auto& d:fill) d.value=U;
    batch(fill);
    for (int k=0;k<100;++k) {
        std::vector<Delta> edits;
        for (int i=0;i<40;++i) {
            Index g{};
            for (int& v:g) v=int(rng()%8)-4+16*(int(rng()%3)-1);
            edits.push_back({g,F});
            edits.push_back({g,State(rng()%3)});
        }
        batch(edits);
    }
    bool rejected=false;
    try { History wrong(path,"epoch2"); } catch (const std::runtime_error&) { rejected=true; }
    require(rejected);
}
void testRevisit(const std::string& path) {
    // A and B overlap partially. C is a teleport. Clear only outgoing slots.
    Box a{{-20,-4,-18},{9,8,17}}, b{{-11,-6,-14},{18,6,21}},
        c{{45,35,20},{74,47,55}};
    Box window=a;
    Grid local,world;
    History h(path,"revisit");
    for (Box next:{b,c,a,b,a}) {
        std::vector<Delta> updates;
        for (int i=0;i<500;++i) {
            Index p{};
            for (int j=0;j<3;++j)
                p[j]=window.lo[j]+int(rng()%(window.hi[j]-window.lo[j]));
            S s=rng()%4 ? F : O;
            local[p]=world[p]=s;
            updates.push_back({p,s});
        }
        h.commit(updates);
        auto diff=slide(window,next);
        for (auto out:diff.outgoing)
            for (auto it=local.begin();it!=local.end();)
                if (inside(it->first,out)) it=local.erase(it); else ++it;
        for (auto in:diff.incoming)
            for (const auto& run:h.known(in))
                for (Index p=run.begin;p[2]<run.end_z;++p[2])
                    require(local.emplace(p,run.value).second);
        Grid expected;
        for (auto [p,s]:world) if (inside(p,next)) expected[p]=s;
        require(local==expected);
        window=next;
    }
}
void testBatch() {
    Model m{-2,-0.4f,0.9f,3,0.65f,-0.27f};
    HitPriorityBatch optimized(m);
    std::array<float,4096> L{},ref{};
    int events=0,skipped=0,visited=0,unique=0;
    for (int k=0;k<100;++k) {
        int hits[4096]={},miss[4096]={};
        for (int j=0;j<20000;++j) {
            int i=rng()%(j%2 ? 4096 : 512);
            bool hit=(rng()%100)<(k<35?0u:8u);
            if (hit) ++hits[i]; else ++miss[i];
            ++events;
            skipped+=!optimized.add(i,hit,L[i]);
        }
        std::map<int,S> expected,actual;
        for (int i=0;i<4096;++i) {
            unique+=bool(hits[i] || miss[i]);
            auto before=m.classify(ref[i]);
            ref[i]=std::clamp(ref[i]+(hits[i]?hits[i]*m.hit:miss[i]*m.miss),m.low,m.high);
            if (m.classify(ref[i])!=before) expected[i]=m.classify(ref[i]);
        }
        visited+=optimized.flush(L,[&](int i,State,State s){actual[i]=s;});
        require(L==ref && expected==actual);
    }
    std::cout<<"events "<<events<<" skipped counter updates "<<skipped
             <<" unique events by cell/batch "<<unique<<" fused "<<visited<<"\n";
}
void testCacheAndRetry() {
    for (size_t cap:{0,1,4}) {
        History h(":memory:","cache",cap);
        Index a{-1,0,0}, b{0,0,0};
        h.commit({{a,F}});
        require(h.attempted({a,1},42));
        require(h.ready(blockOf(a),41).size()==5);
        require(h.ready(blockOf(a),42).size()==6);
        for (int j=1;j<20;++j) require(h.at({j*16,0,0})==U);
        auto stats=h.cacheStats();
        require(stats.resident<=cap && (cap==0 || stats.evictions>0));
        require(h.at(a)==F);
        h.commit({{b,O}});
        require(h.candidates(blockOf(a)).size()==5 && h.at(b)==O);
        h.commit({{b,U}});
        require(h.ready(blockOf(a),0).size()==6);
        require(h.at(b)==U);
    }
}

int main() {
    {
        History h(":memory:","snapshot",1);
        Index left{-48,3,-1},right{53,-4,16};
        h.commit({{left,O},{right,O},{{1,2,3},F}});
        require(h.occupiedSnapshot(0).empty());
        require(h.occupiedSnapshot(1)==std::vector<Index>{left});
        require(h.occupiedSnapshot(3)==std::vector<Index>{left,right});
        h.commit({{left,F}});
        require(h.occupiedSnapshot(3)==std::vector<Index>{right});
    }
    testCacheAndRetry();
    char tmp[]="/tmp/history-check-XXXXXX";
    if (!mkdtemp(tmp)) throw std::runtime_error("mkdtemp");
    testCodec();
    testShift();
    testHistory(std::string(tmp)+"/test.sqlite");
    testRevisit(std::string(tmp)+"/revisit.sqlite");
    testBatch();
    std::filesystem::remove_all(tmp);
    std::cout<<"PASS: codec, sliding, restart, frontier faces, retry, probability\n";
}
