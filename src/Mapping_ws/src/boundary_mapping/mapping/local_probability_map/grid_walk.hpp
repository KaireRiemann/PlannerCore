#pragma once
#include "global_history_map/block_hash.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace mapping {
using namespace history;
using Point=std::array<double,3>;

inline int positiveMod(int v,int n) { int m=v%n; return m<0 ? m+n : m; }
inline size_t ringAddress(Block b,Index n) {
    return positiveMod(b[0],n[0])+n[0]*(positiveMod(b[1],n[1])+n[1]*positiveMod(b[2],n[2]));
}
inline int cellOffset(Index g) {
    static_assert(N==16,"ring tile offsets use 4 bits per coordinate");
    return (unsigned(g[0])&15u) | ((unsigned(g[1])&15u)<<4) | ((unsigned(g[2])&15u)<<8);
}
inline Index worldCell(Block b,int i) {
    return {N*b[0]+i%N,N*b[1]+i/N%N,N*b[2]+i/(N*N)};
}
inline bool inside(Box w,Index g) {
    for (int a=0;a<3;++a) if (g[a]<w.lo[a] || g[a]>=w.hi[a]) return false;
    return true;
}
inline Index quantize(Point p,double r) {
    Index g;
    for (int a=0;a<3;++a) {
        double v=std::floor(p[a]/r);
        if (!(std::abs(v)<(1<<27))) throw std::out_of_range("invalid grid position");
        g[a]=int(v);
    }
    return g;
}

// 从窗内起步，dir 为单位向量。每次返回射线在半开体素内的正长度线段（米）。
// stop 指向真实命中格时不再给该格投穿越票。棱角处同时跨轴。
template<class Visit>
void walkSegment(Box win,double r,Point o,Point dir,double begin,double end,
                 const Index* stop,Visit&& visit) {
    if (end<=begin) return;
    Point start{},crossing{},stride{};
    Index step{};
    for (int a=0;a<3;++a) start[a]=o[a]+dir[a]*begin;
    Index g=quantize(start,r);
    for (int a=0;a<3;++a) {
        step[a]=(dir[a]>0)-(dir[a]<0);
        if (step[a]==0) { crossing[a]=stride[a]=std::numeric_limits<double>::infinity(); continue; }
        if (dir[a]<0 && start[a]==g[a]*r) --g[a];
        crossing[a]=((g[a]+(step[a]>0))*r-o[a])/dir[a];
        stride[a]=r/std::abs(dir[a]);
    }
    double t=begin;
    while (t<end && inside(win,g) && !(stop && g==*stop)) {
        const double next=std::min({crossing[0],crossing[1],crossing[2]});
        if (next>t) visit(g,std::min(next,end)-t);
        if (next>=end) break;
        const double eps=16*std::numeric_limits<double>::epsilon()*std::max(1.,std::abs(next));
        for (int a=0;a<3;++a) if (crossing[a]<=next+eps) {
            g[a]+=step[a]; crossing[a]+=stride[a];
        }
        t=next;
    }
}
} // namespace mapping
