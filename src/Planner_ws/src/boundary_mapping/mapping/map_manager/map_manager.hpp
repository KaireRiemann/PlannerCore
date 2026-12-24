#pragma once
#include "global_history_map/history_storage.hpp"
#include "local_probability_map/rolling_buffer.hpp"
#include "fine_obstacle_map/fine_map.hpp"

namespace mapping {
// Single writer. One scan is one frozen hit-priority batch. A storage error
// invalidates this instance: reopen the last committed snapshot before retry.
class Mapper {
    Config cfg;
    History db;
    RollingBuffer buffer;
    std::unique_ptr<FineMap> fine;
    bool initialized=false, failed=false;
    void move(Index origin,Stats& stats);
public:
    Mapper(const Config& config,const std::string& file,const std::string& map_id);
    Stats integrate(Point lidar_world,const std::vector<Point>& cloud_world,uint64_t stamp_ns=0);
    const ObservationManager& observations() const { return buffer.observations(); }
    const FineMap* fineMap() const { return fine.get(); }
    LayerView layers(Index parent) const {
        const auto coarse=local(parent);
        return fine ? fine->summarize(parent,coarse) : LayerView{coarse};
    }
    Index grid(Point p) const { return buffer.grid(p); }
    Box window() const { return buffer.window(); }
    bool contains(Index g) const { return initialized && !failed && buffer.contains(g); }
    float logOdds(Index g) const;
    // 以下两个接口分别面向实时查询与历史探索，调用者应明确选择。
    State local(Index g) const { return cfg.model.classify(logOdds(g)); }
    State historical(Index g) const { return db.at(g); }
    std::vector<Index> frontierCells(Box box) const;
    bool attempted(Face face,int64_t retry_at) { return db.attempted(face,retry_at); }
    /** @brief 提供观测专用写入口，不开放几何修改。
     * @return 借用至 Mapper 析构，限建图单写线程。
     */
    ViewStore &viewStore() {
        return db.viewStore();
    }
    const History& historyMap() const { return db; }
    const Config& config() const { return cfg; }
};
} // namespace mapping
