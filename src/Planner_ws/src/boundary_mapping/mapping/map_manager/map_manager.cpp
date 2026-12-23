#include "map_manager.hpp"
#include "local_probability_map/raycast.hpp"
#include <sstream>
#include <iomanip>
#include <chrono>

namespace mapping {
namespace {
std::string identity(const Config& c,const std::string& id) {
    if (id.empty() || !std::isfinite(c.resolution) || c.resolution<=0 ||
        !std::isfinite(c.range) || !(c.blind>=0 && c.range>c.blind) ||
        !(c.model.free_limit<0 && c.model.occ_limit>0))
        throw std::invalid_argument("invalid mapping config");
    HitPriorityBatch check(c.model);
    size_t total=1;
    for (int n:c.blocks) {
        if (n<1 || n>63 || !(n%2)) throw std::invalid_argument("need odd positive block counts <=63");
        total*=n;
    }
    if (total>4096) throw std::invalid_argument("window exceeds block budget");
    std::ostringstream s;
    s<<id<<"/floor/origin0/"<<std::setprecision(17)<<c.resolution;
    return s.str();
}
}
Mapper::Mapper(const Config& c,const std::string& file,const std::string& id)
    :cfg(c),db(file,identity(c,id),c.cache_blocks),buffer(c),
     fine(c.fine_grid ? std::make_unique<FineMap>(c) : nullptr) {}
Stats Mapper::integrate(Point o,const std::vector<Point>& cloud,uint64_t stamp_ns) {
    if (failed) throw std::logic_error("mapper needs restart after failure");
    Index center=grid(o);
    Stats stats;
    try {
        using Clock=std::chrono::steady_clock;
        auto t0=Clock::now();
        move(center,stats);
        buffer.beginFrame(o,stamp_ns);
        Stats near;
        if (fine) fine->prepare(o,stamp_ns,stats);
        auto t1=Clock::now();
        const bool joint=fine && cfg.hierarchical_raycast;
        if (joint) fine->castHierarchical(buffer,cfg,o,cloud,stats,near);
        else for (auto p:cloud) raycast(buffer,cfg,o,p,stats);
        auto t2=Clock::now();
        auto confirmed=buffer.flush(stats);
        auto t3=Clock::now();
        if (fine && !joint) fine->castIndependent(o,cloud,near);
        auto tr=Clock::now();
        if (fine) fine->finish(stats,near);
        auto tf=Clock::now();
        if (!confirmed.empty()) stats.written=db.commit(confirmed);
        auto t4=Clock::now();
        using Ms=std::chrono::duration<double,std::milli>;
        stats.slide_ms=Ms(t1-t0).count();
        stats.ray_ms=Ms(t2-t1).count();
        stats.fusion_ms=Ms(t3-t2).count();
        if (fine) {
            stats.fine_ms=Ms(tf-t3).count();
            if (!joint) stats.fine_ray_ms=Ms(tr-t3).count();
        }
        stats.history_ms=Ms(t4-tf).count();
    } catch (...) { failed=true; throw; }
    return stats;
}
} // namespace mapping
