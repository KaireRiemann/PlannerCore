#include "raycast.hpp"

namespace mapping {
namespace {
// 整除向负无穷取整。在负半轴上 -1 和 -2 都属于父格 -1。
inline int parentOf(int v) { return (v-int(unsigned(v)&1u))/2; }

struct Extent {
    double end;
    bool hit;
    Index target{};
};

Extent clip(const RollingBuffer& grid,Point o,Point dir,Point p,double len,double range,double r) {
    auto w=grid.window();
    Extent e{std::min(len,range),len<=range};
    for (int a=0;a<3;++a) {
        const double lo=w.lo[a]*r,hi=w.hi[a]*r;
        if (p[a]<lo || p[a]>=hi) e.hit=false;
        if (dir[a]!=0) e.end=std::min(e.end,((dir[a]>0?hi:lo)-o[a])/dir[a]);
    }
    if (e.hit) {
        e.target=quantize(p,r);
        e.hit=inside(w,e.target);
    }
    return e;
}
} // namespace

void raycastHierarchical(RollingBuffer& coarse,RollingBuffer& fine,const Config& cfg,
                         Point o,Point p,Stats& stats,Stats& near) {
    Point d{p[0]-o[0],p[1]-o[1],p[2]-o[2]};
    const double len=std::hypot(d[0],d[1],d[2]);
    if (!std::isfinite(len) || len<=cfg.blind) return;
    for (auto& v:d) v/=len;
    const double r=cfg.resolution,h=r*0.5;
    const Extent outer=clip(coarse,o,d,p,len,cfg.range,r);
    if (outer.end<=cfg.blind) return;
    ++stats.rays;
    if (outer.hit) { coarse.add(outer.target,&p,0.,stats); ++stats.hits; }
    const Extent inner=clip(fine,o,d,p,len,cfg.range,h);
    if (inner.end<=cfg.blind) {
        // 盲区已覆盖本方向的整个细窗。
        walkSegment(coarse.window(),r,o,d,cfg.blind,outer.end,outer.hit ? &outer.target : nullptr,
                    [&](Index g,double chord){ coarse.add(g,nullptr,chord,stats); });
        return;
    }
    ++near.rays;
    if (inner.hit) { fine.add(inner.target,&p,0.,near); ++near.hits; }

    Point start{},cross{},stride{},parent_cross{};
    Index step{},parent{};
    for (int a=0;a<3;++a) start[a]=o[a]+d[a]*cfg.blind;
    Index child=quantize(start,h);
    for (int a=0;a<3;++a) {
        step[a]=(d[a]>0)-(d[a]<0);
        if (d[a]<0 && start[a]==child[a]*h) --child[a];
        parent[a]=parentOf(child[a]);
        if (!step[a]) {
            cross[a]=parent_cross[a]=stride[a]=std::numeric_limits<double>::infinity();
            continue;
        }
        cross[a]=((child[a]+(step[a]>0))*h-o[a])/d[a];
        stride[a]=h/std::abs(d[a]);
        // 父面时间保留独立粗层的舍入顺序，避免逐段累加改变穿越阈值。
        parent_cross[a]=((parent[a]+(step[a]>0))*r-o[a])/d[a];
    }

    double t=cfg.blind,enter=t;
    double exit=std::min({parent_cross[0],parent_cross[1],parent_cross[2]});
    auto advanceParent=[&]() {
        const double eps=16*std::numeric_limits<double>::epsilon()*std::max(1.,std::abs(exit));
        for (int a=0;a<3;++a) if (parent_cross[a]<=exit+eps) {
            parent[a]+=step[a];
            parent_cross[a]+=2*stride[a];
        }
        enter=exit;
        exit=std::min({parent_cross[0],parent_cross[1],parent_cross[2]});
    };

    // 每轴一位。沿正向驶出奇数子格、负向驶出偶数子格时跨父面。
    unsigned mask=0;
    for (int a=0;a<3;++a)
        if ((unsigned(child[a])&1u)==unsigned(step[a]>0)) mask|=1u<<a;
    while (inside(fine.window(),child) && !(inner.hit && child==inner.target)) {
        const double next=std::min({cross[0],cross[1],cross[2]});
        if (next>t) fine.add(child,nullptr,std::min(next,inner.end)-t,near);
        if (next>=inner.end) break;
        const double eps=16*std::numeric_limits<double>::epsilon()*std::max(1.,std::abs(next));
        unsigned axes=0;
        for (int a=0;a<3;++a) if (cross[a]<=next+eps) {
            axes|=1u<<a;
            child[a]+=step[a];
            cross[a]+=stride[a];
        }
        // 棱角同时跨多个父面也只发一票。粗细层舍入可能不同，
        // 父面的并轴和弦长由父面自身的交点时间决定。
        if ((axes&mask) && exit<inner.end && !(outer.hit && parent==outer.target)) {
            if (exit>enter) {
                coarse.add(parent,nullptr,exit-enter,stats);
                ++stats.near_parent_passes;
            }
            advanceParent();
        }
        mask^=axes;
        t=next;
    }
    // 先结清最后一个父格，再沿用跨面后的整数父坐标和时间继续走粗格。
    // 不在交点处重新 floor 或人为前推 epsilon，负向及多轴同穿也无需补格。
    stats.handoffs+=inner.end<outer.end;
    // 通常只有末段。并轴容差使两层跨面次数不同时，结清尚未处理的父格。
    while (inside(fine.window(),{2*parent[0],2*parent[1],2*parent[2]})) {
        if (outer.hit && parent==outer.target) return;
        if (exit>enter) {
            coarse.add(parent,nullptr,std::min(exit,outer.end)-enter,stats);
            ++stats.near_parent_passes;
        }
        if (exit>=outer.end) return;
        advanceParent();
    }
    while (inside(coarse.window(),parent) && !(outer.hit && parent==outer.target)) {
        if (exit>enter) coarse.add(parent,nullptr,std::min(exit,outer.end)-enter,stats);
        if (exit>=outer.end) return;
        advanceParent();
    }
}
} // namespace mapping
