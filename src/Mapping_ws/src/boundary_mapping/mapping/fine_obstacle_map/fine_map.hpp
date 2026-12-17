#pragma once
#include "local_probability_map/rolling_buffer.hpp"

namespace mapping {
// 查询时合成风险，绝不把子格 posterior 再加回父格。
struct LayerView {
    State coarse;
    bool refined=false;
    int occupied=0,free=0;
    State strict() const {
        if (!refined || coarse==State::Occupied) return coarse;
        if (occupied) return State::Occupied;
        return coarse==State::Free && free==8 ? State::Free : State::Unknown;
    }
};

// 世界原点与粗层一致。每边 2 倍细分，3³ 个块只保留近场。
// 滑入从未知开始，重叠区原样保留，滑出不写历史库。
class FineMap {
    Config cfg;
    RollingBuffer buffer;
    bool ready=false;
public:
    explicit FineMap(const Config& coarse);
    void prepare(Point origin,uint64_t stamp_ns,Stats& stats);
    void castIndependent(Point origin,const std::vector<Point>& cloud,Stats& near);
    void castHierarchical(RollingBuffer& coarse,const Config& config,Point origin,
                          const std::vector<Point>& cloud,Stats& stats,Stats& near);
    void finish(Stats& stats,Stats& near);
    const RollingBuffer& grid() const { return buffer; }
    double resolution() const { return cfg.resolution; }
    State local(Index child) const { return cfg.model.classify(buffer.logOdds(child)); }
    LayerView summarize(Index parent,State coarse) const;
};
} // namespace mapping
