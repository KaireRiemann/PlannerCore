#pragma once
#include "rolling_buffer.hpp"

namespace mapping {
// 整除向负无穷取整。在负半轴上 -1 和 -2 都属于父格 -1。
inline int parentOf(int v) { return (v-int(unsigned(v)&1u))/2; }

struct Extent {
    double end;
    bool hit;
    Index target{};
};

inline Extent clip(const RollingBuffer& grid,Point o,Point dir,Point p,double len,double range,double r) {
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
} // namespace mapping
