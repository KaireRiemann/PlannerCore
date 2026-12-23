#include "map_manager.hpp"
namespace history {
namespace {
std::vector<Box> difference(Box a, Box b) {
    Box cut;
    for (int i=0; i<3; ++i) {
        cut.lo[i] = std::max(a.lo[i], b.lo[i]);
        cut.hi[i] = std::min(a.hi[i], b.hi[i]);
    }
    if (!valid(cut)) return {a};
    std::vector<Box> out;
    for (int i=0; i<3; ++i) {
        Box left=a, right=a;
        left.hi[i]=cut.lo[i]; right.lo[i]=cut.hi[i];
        if (valid(left)) out.push_back(left);
        if (valid(right)) out.push_back(right);
        a.lo[i]=cut.lo[i]; a.hi[i]=cut.hi[i];
    }
    return out;
}
}
Shift slide(Box a, Box b) {
    checkBox(a); checkBox(b);
    return {difference(a,b), difference(b,a)};
}
} // namespace history
namespace mapping {
void Mapper::move(Index origin,Stats& stats) {
    Block center=blockOf(origin);
    Box next;
    for (int a=0;a<3;++a) {
        next.lo[a]=(center[a]-cfg.blocks[a]/2)*N;
        next.hi[a]=next.lo[a]+cfg.blocks[a]*N;
    }
    auto win=buffer.window();
    if (initialized && next.lo==win.lo) return;
    stats.shifted=initialized;
    auto incoming=initialized ? slide(win,next).incoming : std::vector<Box>{next};
    // The outgoing slots have already been committed. Aligned incoming blocks
    // alias exactly their ring addresses. Never publish these resets as deltas.
    for (Box box:incoming) buffer.restore(box,db.known(box),stats);
    buffer.bind(next);
    initialized=true;
}
} // namespace mapping
