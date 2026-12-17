#include "raycast.hpp"
namespace mapping {
namespace {
bool finite(Point p) {
    return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]);
}
}
void raycast(RollingBuffer& buffer,const Config& cfg,Point o,Point p,Stats& stats) {
    Box win=buffer.window();
    if (!finite(p)) return;
    Point dir{};
    for (int a=0;a<3;++a) dir[a]=p[a]-o[a];
    double len=std::hypot(dir[0],dir[1],dir[2]);
    if (!std::isfinite(len) || len<=cfg.blind) return;
    const double r=cfg.resolution;
    double end=std::min(len,cfg.range);
    bool hit=len<=cfg.range;
    for (int a=0;a<3;++a) {
        dir[a]/=len;
        double lower=win.lo[a]*r, upper=win.hi[a]*r;
        if (p[a]<lower || p[a]>=upper) hit=false;
        if (dir[a]!=0) end=std::min(end,((dir[a]>0?upper:lower)-o[a])/dir[a]);
    }
    if (end<=cfg.blind) return;
    const Index target=hit ? buffer.grid(p) : Index{};
    if (hit && !buffer.contains(target)) hit=false;
    ++stats.rays;
    if (hit) { buffer.add(target,&p,0.,stats); ++stats.hits; }
    walkSegment(win,r,o,dir,cfg.blind,end,hit ? &target : nullptr,[&](Index g,double chord) {
        buffer.add(g,nullptr,chord,stats);
    });
}
} // namespace mapping
