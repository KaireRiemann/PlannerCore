#pragma once
#include "local_probability_map/grid_walk.hpp"
#include "local_probability_map/probability_update.hpp"
#include <memory>

namespace mapping {
enum class Visibility { Outside, Unobserved, Occluded, Grazed, Traversed, Hit };

// 独立的帧票。hit 与 crossed 可以同时成立，清除候选必须排除同帧命中。
struct Evidence {
    bool hit=false,crossed=false,qualified=false;
    State before=State::Unknown; // 只对直接观测有效，含滑入先验
    bool observed() const { return hit || crossed; }
    bool clearVote() const { return qualified && !hit; }
};

struct HitSample {
    Point endpoint;  // 该格本帧第一个真实回波，保留亚体素坐标
    float previous_log_odds;
};

class ObservationFrame {
    friend class ObservationManager;
    friend class RollingBuffer;
    using Plane=std::array<uint64_t,64>;
    struct Tile {
        Plane hits{},passes{},long_passes{},was_free{},was_occupied{};
        Evidence at(int i) const;
    };
    Index dims;
    Box box{};
    Point sensor{};
    double res,range,min_chord;
    Model model;
    uint64_t sequence=0,time_ns=0;
    std::vector<std::unique_ptr<Tile>> tiles;
    std::vector<Block> active;
    std::vector<HitSample> samples;
    mutable std::vector<Plane> shadows;
    mutable bool built=false;
    void buildShadows() const;
    void reset(Box win,Point origin,uint64_t id,uint64_t stamp);
    void activate(size_t slot,Block b);
    // 同格所有射线已按帧合并，qualified 为各次独立弦长判断的 OR。
    void recordBatch(size_t slot,int i,float old,bool hit,bool pass,bool qualified) {
        auto& t=*tiles[slot];
        const int w=i>>6;
        const uint64_t bit=uint64_t(1)<<(i&63);
        if (old<model.free_limit) t.was_free[w]|=bit;
        if (old>=model.occ_limit) t.was_occupied[w]|=bit;
        if (hit) t.hits[w]|=bit;
        if (pass) t.passes[w]|=bit;
        if (qualified) t.long_passes[w]|=bit;
    }
    // 在概率计数前调用。饱和跳过、hit 覆盖 miss 均不丢失观测。
    void record(size_t slot,int i,float old,const Point* endpoint,double chord) {
        auto& t=*tiles[slot];
        const int w=i>>6;
        const uint64_t bit=uint64_t(1)<<(i&63);
        if (!((t.hits[w]|t.passes[w])&bit)) {
            if (old<model.free_limit) t.was_free[w]|=bit;
            if (old>=model.occ_limit) t.was_occupied[w]|=bit;
        }
        if (endpoint) {
            if (!(t.hits[w]&bit)) samples.push_back({*endpoint,old});
            t.hits[w]|=bit;
        } else {
            t.passes[w]|=bit;
            if (chord>=min_chord) t.long_passes[w]|=bit;
        }
    }
public:
    ObservationFrame(Index blocks,double r,double max_range,double fraction,Model m)
        :dims(blocks),res(r),range(max_range),min_chord(r*fraction),model(m),
         tiles(size_t(blocks[0])*blocks[1]*blocks[2]) {}
    uint64_t id() const { return sequence; }
    uint64_t stampNs() const { return time_ns; }
    Box window() const { return box; }
    Point origin() const { return sensor; }
    double resolution() const { return res; }
    const std::vector<HitSample>& hits() const { return samples; }
    Evidence direct(Index g) const;
    // 首次查询非直接观测格时才沿代表回波生成遮挡见证。它不参与概率更新。
    Visibility visibility(Index g) const;
    bool shadowsBuilt() const { return built; }
    size_t payloadBytes() const;
    template<class Visitor> void forEachOccluded(Visitor&& visit) const {
        if (samples.empty()) return;
        if (!built) buildShadows();
        for (int x=box.lo[0]/N;x<box.hi[0]/N;++x)
        for (int y=box.lo[1]/N;y<box.hi[1]/N;++y)
        for (int z=box.lo[2]/N;z<box.hi[2]/N;++z) {
            Block b{x,y,z};
            const auto slot=ringAddress(b,dims);
            for (int w=0;w<64;++w) {
                auto bits=shadows[slot][w];
                if (const auto& t=tiles[slot]) bits&=~(t->hits[w]|t->passes[w]);
                for (;bits;bits&=bits-1) visit(worldCell(b,64*w+__builtin_ctzll(bits)));
            }
        }
    }
    template<class Visitor> void forEachObserved(Visitor&& visit) const {
        for (Block b:active) {
            const Tile& t=*tiles[ringAddress(b,dims)];
            for (int w=0;w<64;++w) {
                for (auto bits=t.hits[w]|t.passes[w];bits;bits&=bits-1) {
                    const int i=64*w+__builtin_ctzll(bits);
                    visit(worldCell(b,i),t.at(i));
                }
            }
        }
    }
};

struct FrameVotes {
    size_t covered=0,hits=0,mixed=0,clear=0,grazed=0;
    uint64_t last_hit_ns=0,last_clear_ns=0;
};

// 与 Mapper 同线程。只读视图在下一次 integrate 前使用，长期消费方复制候选即可。
class ObservationManager {
    std::vector<ObservationFrame> ring;
    size_t used=0,head=0;
    uint64_t sequence=0;
public:
    ObservationManager(size_t depth,Index blocks,double r,double range,double fraction,Model m);
    ObservationFrame* begin(Box box,Point sensor,uint64_t stamp_ns);
    const ObservationFrame* frame(size_t age=0) const;
    size_t size() const { return used; }
    size_t payloadBytes() const;
    FrameVotes votes(Index g) const;
};
} // namespace mapping
