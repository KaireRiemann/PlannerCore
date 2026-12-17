#include "frontier_extractor.hpp"
namespace history {
Masks extractFaces(Work& w,Index p) {
    Column c=w.column(p);
    Masks m{};
    if (!c.free) return m;
    for (int d=0;d<4;++d) {
        Index n=p; n[d/2]+=d%2 ? 1 : -1;
        m[d]=c.free & ~w.column(n).known();
    }
    unsigned below=c.known()<<1, above=c.known()>>1;
    Index n=p;
    if (c.free&1) { n[2]=p[2]-N; below|=w.column(n).known()>>15; }
    if (c.free&0x8000) { n[2]=p[2]+N; above|=(w.column(n).known()&1)<<15; }
    m[4]=c.free & ~below; m[5]=c.free & ~above;
    return m;
}
} // namespace history
