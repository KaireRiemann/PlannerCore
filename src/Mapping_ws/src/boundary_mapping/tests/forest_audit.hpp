#pragma once
// 森林小场景专用稠密对照。只参与离线回归，不进入在线建图节点。
#include "map_manager/cloud_callback.hpp"
#include <fstream>
#include <iostream>
#include <filesystem>

namespace audit {
using namespace mapping;
class ForestAudit {
    // 参考数组以全局格寻址，覆盖测试中所有窗口并为六邻域留空。
    static constexpr int side=128, depth=80;
    static constexpr size_t count=side*side*depth;
    std::vector<float> odds=std::vector<float>(count);
    std::vector<float> fine_odds;
    Box prev_fine{};
    std::vector<State> archive=std::vector<State>(count);
    std::vector<int> hits=std::vector<int>(count),miss=std::vector<int>(count);
    std::vector<uint8_t> qualified=std::vector<uint8_t>(count);
    Box prev{};
    std::ofstream csv;
    std::string database;
    static int id(Index g) {
        return ((g[0]+48)*side+g[1]+64)*depth+g[2]+32;
    }
    static bool in(Index g,Box b) {
        for (int i=0;i<3;++i) if (g[i]<b.lo[i] || g[i]>=b.hi[i]) return false;
        return true;
    }
    static State classify(float l,const Model& m) {
        if (l>=m.occ_limit) return State::Occupied;
        if (l<m.free_limit) return State::Free;
        return State::Unknown;
    }
    // 对照算法求线段与全部格平面的交点，排序后用各区间中点确定经过格。
    // 无递推 DDA，无饱和跳过，独立统计 hit 和 miss。
    void trace(Point o,Point p,const Config& c,Box w) {
        double r=c.resolution;
        Point d;
        Index target;
        for (int i=0;i<3;++i) {
            d[i]=p[i]-o[i];
            target[i]=int(std::floor(p[i]/r));
        }
        double len=std::hypot(d[0],d[1],d[2]);
        if (len<=c.blind) return;
        double start=c.blind/len,stop=std::min(1.,c.range/len);
        bool hit=len<=c.range && in(target,w);
        if (hit) ++hits[id(target)];
        std::vector<double> ts{start,stop};
        ts.reserve(100);
        for (int i=0;i<3;++i) if (d[i]!=0) {
            int a=int(std::floor(o[i]/r)), b=int(std::floor((o[i]+d[i]*stop)/r));
            for (int k=std::min(a,b)+1;k<=std::max(a,b);++k) {
                double t=(k*r-o[i])/d[i];
                if (t>start && t<stop) ts.push_back(t);
            }
        }
        std::sort(ts.begin(),ts.end());
        for (size_t j=1;j<ts.size();++j) {
            if (ts[j]-ts[j-1]<1e-13) continue;
            double t=(ts[j]+ts[j-1])*0.5;
            Index q;
            for (int i=0;i<3;++i) q[i]=int(std::floor((o[i]+d[i]*t)/r));
            if (!in(q,w)) break;
            if (!hit || q!=target) {
                ++miss[id(q)];
                if ((ts[j]-ts[j-1])*len>=r*c.min_chord_fraction) qualified[id(q)]=1;
            }
        }
    }
    // 独立按世界格维护细层真值。重叠格保留，进入格从零起算，绝不使用粗层值。
    void verifyFine(const Mapper& map,const Scan& scan,const Stats& stats) {
        if (!map.fineMap()) return;
        Config c=map.config();
        c.resolution/=2;
        const auto& buffer=map.fineMap()->grid();
        const auto box=buffer.window();
        const auto* f=buffer.observations().frame();
        if (c.observation_frames && (!f || f->stampNs()!=map.observations().frame()->stampNs()))
            throw std::runtime_error("fine observation frame");
        for (int i=0;i<3;++i) {
            const int b=int(std::floor(scan.origin[i]/(16*c.resolution)));
            if (box.lo[i]!=(b-1)*16 || box.hi[i]!=(b+2)*16)
                throw std::runtime_error("fine slide");
        }
        if (box.lo[0]<-48 || box.hi[0]>80 || box.lo[1]<-64 || box.hi[1]>64 ||
            box.lo[2]<-32 || box.hi[2]>48)
            throw std::runtime_error("outside fine audit region");
        if (stats.fine_shifted!=(valid(prev_fine) && box.lo!=prev_fine.lo))
            throw std::runtime_error("fine shift flag");
        if (fine_odds.empty()) fine_odds.resize(count);
        std::fill(hits.begin(),hits.end(),0);
        std::fill(miss.begin(),miss.end(),0);
        std::fill(qualified.begin(),qualified.end(),0);
        for (Point p:scan.points) trace(scan.origin,p,c,box);
        for (int x=box.lo[0];x<box.hi[0];++x)
        for (int y=box.lo[1];y<box.hi[1];++y)
        for (int z=box.lo[2];z<box.hi[2];++z) {
            Index g{x,y,z};
            int k=id(g);
            auto& l=fine_odds[k];
            if (!in(g,prev_fine)) l=0;
            if (f) {
                auto e=f->direct(g);
                if (e.hit!=bool(hits[k]) || e.crossed!=bool(miss[k]) ||
                    e.qualified!=bool(qualified[k]) || (e.observed() && e.before!=classify(l,c.model)))
                    throw std::runtime_error("fine evidence mismatch");
            }
            l=std::clamp(l+(hits[k]?hits[k]*c.model.hit:miss[k]*c.model.miss),c.model.low,c.model.high);
            if (l!=buffer.logOdds(g)) throw std::runtime_error("fine odds mismatch");
        }
        prev_fine=box;
    }
public:
    explicit ForestAudit(const std::filesystem::path& path):csv(path),database((path.parent_path()/"history.sqlite").string()) {
        csv.exceptions(std::ios::failbit|std::ios::badbit);
        csv<<"frame,local_free,local_occ,history_free,history_occ,outside,faces,evictions,odds_errors,history_errors,frontier_errors\n";
    }
    void verify(int frame,const Mapper& map,const Scan& scan,const Stats& stats) {
        const auto& c=map.config();
        Box w=map.window();
        const Box domain{{-48,-64,-32},{80,64,48}};
        for (int i=0;i<3;++i) {
            int lo=(int(std::floor(scan.origin[i]/(c.resolution*16)))-c.blocks[i]/2)*16;
            if (w.lo[i]!=lo || w.hi[i]!=lo+16*c.blocks[i] ||
                w.lo[i]<=domain.lo[i] || w.hi[i]>=domain.hi[i])
                throw std::runtime_error("invalid test bounds");
        }
        std::fill(hits.begin(),hits.end(),0);
        std::fill(miss.begin(),miss.end(),0);
        std::fill(qualified.begin(),qualified.end(),0);
        for (Point p:scan.points) trace(scan.origin,p,c,w);
        const auto* observations=map.observations().frame();
        if (c.observation_frames && (!observations || observations->id()!=uint64_t(frame+1)))
            throw std::runtime_error("missing observation frame");
        const auto m=c.model;
        size_t restored=0,errors=0,history_errors=0,frontier_errors=0;
        int lf=0,lo=0,hf=0,ho=0,outside=0,faces=0;
        for (int x=w.lo[0];x<w.hi[0];++x)
        for (int y=w.lo[1];y<w.hi[1];++y)
        for (int z=w.lo[2];z<w.hi[2];++z) {
            Index q{x,y,z};
            int k=id(q);
            float& l=odds[k];
            if (!in(q,prev)) {
                l=archive[k]==State::Occupied ? m.occ_limit :
                  archive[k]==State::Free ? std::nextafter(m.free_limit,m.low) : 0.f;
                restored+=archive[k]!=State::Unknown;
            }
            if (observations) {
                auto e=observations->direct(q);
                if (e.hit!=bool(hits[k]) || e.crossed!=bool(miss[k]) ||
                    e.qualified!=bool(qualified[k]) || (e.observed() && e.before!=classify(l,m)))
                    throw std::runtime_error("observation mismatch at frame "+std::to_string(frame));
            }
            l=std::clamp(l+(hits[k] ? hits[k]*m.hit : miss[k]*m.miss),m.low,m.high);
            State s=classify(l,m);
            if (s!=State::Unknown) archive[k]=s;
            if (l!=map.logOdds(q)) {
                if (!errors) std::cerr<<"frame "<<frame<<" at "<<x<<","<<y<<","<<z
                    <<" expected "<<l<<" actual "<<map.logOdds(q)<<" h/m "<<hits[k]<<"/"<<miss[k]<<"\n";
                ++errors;
            }
            lf+=s==State::Free; lo+=s==State::Occupied;
        }
        prev=w;
        if (stats.restored!=restored) throw std::runtime_error("wrong slide-in count");
        // 重新从数据库读取，避免依赖被测实例中的缓存。
        History h(database,"replay/world/floor/origin0/0.25",0);
        std::vector<State> actual(count);
        for (auto run:h.known(domain))
            for (auto q=run.begin;q[2]<run.end_z;++q[2]) actual[id(q)]=run.value;
        std::vector<unsigned> masks(count);
        std::optional<Block> cursor;
        for (;;) {
            auto page=h.pending(cursor,17);
            if (page.empty()) break;
            for (auto item:page) {
                cursor=item.block;
                for (auto f:h.candidates(item.block)) {
                    if (!in(f.face.g,domain)) throw std::runtime_error("invalid frontier outside domain");
                    auto& val=masks[id(f.face.g)];
                    unsigned bit=1u<<f.face.dir;
                    if (val&bit) throw std::runtime_error("duplicate face");
                    val|=bit;
                    ++faces;
                }
            }
        }
        constexpr int offsets[]={-side*depth,side*depth,-depth,depth,-1,1};
        for (int x=domain.lo[0];x<domain.hi[0];++x)
        for (int y=domain.lo[1];y<domain.hi[1];++y)
        for (int z=domain.lo[2];z<domain.hi[2];++z) {
            Index q{x,y,z};
            int k=id(q);
            history_errors+=actual[k]!=archive[k];
            hf+=archive[k]==State::Free; ho+=archive[k]==State::Occupied;
            outside+=archive[k]!=State::Unknown && !in(q,w);
            unsigned expected=0;
            if (archive[k]==State::Free)
                for (int d=0;d<6;++d) if (archive[k+offsets[d]]==State::Unknown) expected|=1u<<d;
            frontier_errors+=masks[k]!=expected;
        }
        auto cache=map.historyMap().cacheStats();
        if (cache.resident>cache.capacity) throw std::runtime_error("cache over budget");
        csv<<frame<<','<<lf<<','<<lo<<','<<hf<<','<<ho<<','<<outside<<','<<faces<<','<<cache.evictions
           <<','<<errors<<','<<history_errors<<','<<frontier_errors<<std::endl;
        if (errors || history_errors || frontier_errors) throw std::runtime_error("dense comparison failed");
        verifyFine(map,scan,stats);
    }
};
} // namespace audit
