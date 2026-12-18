#pragma once
#include "observation_manager/observation_manager.hpp"
#include <memory>
#include <string>

namespace mapping {
using namespace history;

enum class RayUpdates { Direct, Block, Saturated, Sorted, Simd };
inline RayUpdates parseRayUpdates(const std::string& name) {
    if (name=="direct") return RayUpdates::Direct;
    if (name=="block") return RayUpdates::Block;
    if (name=="saturated") return RayUpdates::Saturated;
    if (name=="simd") return RayUpdates::Simd;
    if (name=="sorted") return RayUpdates::Sorted;
    throw std::invalid_argument("ray_updates must be direct, block, saturated, sorted or simd");
}

struct Config {
    double resolution=0.25, blind=0.5, range=8;
    // Odd block counts. The center block follows the sensor.
    Index blocks{5,5,3};
    Model model{-2.f,-0.4f,0.9f,3.f,0.65f,-0.27f};
    size_t cache_blocks=256;
    size_t observation_frames=4; // 0 关闭，最多 8 帧
    double min_chord_fraction=0.5;
    bool fine_grid=false;
    bool hierarchical_raycast=true; // 仅在 fine_grid 开启时使用
    RayUpdates ray_updates=RayUpdates::Block; // 仅分层路径，Direct 保留逐次记录
};
struct Stats {
    size_t rays=0, hits=0, visits=0, counted=0, fused=0;
    size_t transitions=0, restored=0;
    double slide_ms=0, ray_ms=0, fusion_ms=0, history_ms=0;
    bool shifted=false;
    Change written{};
    // 双层射线总耗时 = ray_ms + fine_ray_ms。后者仅独立双遍非零，包含在 fine_ms 中。
    double fine_ms=0,fine_ray_ms=0;
    size_t fine_rays=0,fine_hits=0,fine_visits=0,fine_counted=0,fine_fused=0;
    size_t near_parent_passes=0,handoffs=0;
    bool fine_shifted=false;
    size_t pass_cells=0,fast_skips=0,fine_pass_cells=0,fine_fast_skips=0;
    size_t sorted_rays=0,scratch_bytes=0;
    double sort_ms=0;
    size_t simd_rays=0,simd_packets=0,simd_slots=0,simd_active=0,block_runs=0;
};

// 只管理局部概率和每批访问过的槽。未知状态不向历史库发撤销事件。
class RollingBuffer {
    struct Slot {
        std::array<float,4096> odds{};
        std::unique_ptr<HitPriorityBatch> batch;
    };
    Config cfg;
    std::vector<Slot> slots;
    // 仅在滑窗时更新。DDA 内循环按窗内相对块索引查环槽，避免逐格有符号取余。
    std::vector<uint16_t> lookup;
    std::vector<Index> active;
    std::vector<std::unique_ptr<HitPriorityBatch>> pool;
    Box win{};
    size_t address(Block b) const;
    ObservationManager observations_;
    ObservationFrame* current=nullptr;
    // 块内每格一个字。低位是 miss 次数，命中后改为该格的 HitVotes 下标。
    static constexpr uint32_t Qualified=1u<<31,Passed=1u<<30,Hit=1u<<29,Low=1u<<28;
    static constexpr uint32_t Payload=Low-1;
    struct VoteTile {
        std::array<uint32_t,4096> cells{};
        std::array<uint64_t,64> touched{};
        const float* odds=nullptr;
        void mark(int i) { touched[i>>6]|=uint64_t(1)<<(i&63); }
    };
    struct HitVotes { uint32_t first; int32_t count; };
    std::vector<HitVotes> hit_votes;
    std::vector<std::unique_ptr<VoteTile>> vote_pool;
    std::vector<VoteTile*> staging;
    double min_chord;
    size_t relative(Index g) const {
        const auto x=unsigned(g[0]-win.lo[0])/N;
        const auto y=unsigned(g[1]-win.lo[1])/N;
        const auto z=unsigned(g[2]-win.lo[2])/N;
        return x+cfg.blocks[0]*(y+cfg.blocks[1]*z);
    }
    // 私有轨迹仅供运行时检测通过的 SIMD 入口按原始射线顺序合并。
    friend void castSimd(RollingBuffer&,RollingBuffer&,const Config&,Point,const std::vector<Point>&,Stats&,Stats&);
    void stageTrace(const uint32_t* events,size_t count,Stats& stats);
    VoteTile& activateVotes(size_t key,Index g);
    std::vector<Delta> flushVotes(Stats& stats,bool emit_history);
public:
    explicit RollingBuffer(const Config& config);
    void restore(Box incoming,const std::vector<Span>& prior,Stats& stats);
    void bind(Box box);
    void beginFrame(Point origin,uint64_t stamp_ns) {
        current=observations_.begin(win,origin,stamp_ns);
    }
    const ObservationManager& observations() const { return observations_; }
    void add(Index g,const Point* endpoint,double chord,Stats& stats);
    static constexpr size_t max_batch_rays=Payload;
    void stageHit(Index g,const Point& point,uint32_t sequence,Stats& stats);
    // 调用方保证每条射线在同一层每格至多一次，并限制批大小。
    template<RayUpdates mode>
    void stagePass(Index g,double chord,uint32_t sequence,Stats& stats) {
        ++stats.visits;
        const auto key=relative(g);
        auto* tile=staging[key];
        if (!tile) tile=&activateVotes(key,g);
        const int i=cellOffset(g);
        auto& word=tile->cells[i];
        if constexpr (mode!=RayUpdates::Block) {
            // 本帧已有有效穿越且帧初已饱和，才可省去长度判断和写回。
            if ((word&(Low|Qualified))==(Low|Qualified)) { ++stats.fast_skips; return; }
        }
        if (!word) {
            tile->mark(i);
            if constexpr (mode!=RayUpdates::Block)
                if (tile->odds[i]==cfg.model.low) word=Low;
        }
        if constexpr (mode==RayUpdates::Sorted) {
            // 所有 hit 已按原序登记，统计原始顺序下早于首个 hit 的 miss。
            if (word&Hit) stats.counted+=sequence<hit_votes[word&Payload].first;
        }
        word+=!(word&(Low|Hit));
        word|=Passed | (chord>=min_chord ? Qualified : 0u);
    }
    std::vector<Delta> flush(Stats& stats,bool emit_history=true);
    Index grid(Point p) const;
    Box window() const { return win; }
    bool contains(Index g) const;
    float logOdds(Index g) const;
};
} // namespace mapping
