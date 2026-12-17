#pragma once
#include "observation_manager/observation_manager.hpp"
#include <memory>
#include <string>

namespace mapping {
using namespace history;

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
public:
    explicit RollingBuffer(const Config& config);
    void restore(Box incoming,const std::vector<Span>& prior,Stats& stats);
    void bind(Box box);
    void beginFrame(Point origin,uint64_t stamp_ns) {
        current=observations_.begin(win,origin,stamp_ns);
    }
    const ObservationManager& observations() const { return observations_; }
    void add(Index g,const Point* endpoint,double chord,Stats& stats);
    std::vector<Delta> flush(Stats& stats,bool emit_history=true);
    Index grid(Point p) const;
    Box window() const { return win; }
    bool contains(Index g) const;
    float logOdds(Index g) const;
};
} // namespace mapping
