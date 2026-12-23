#include "map_manager.hpp"
#include <algorithm>
namespace mapping {
float Mapper::logOdds(Index g) const {
    if (!contains(g)) throw std::out_of_range("invalid local query");
    return buffer.logOdds(g);
}

std::vector<Index> Mapper::frontierCells(Box box) const {
    checkBox(box);
    auto last=box.hi;
    for (int& v:last) --v;
    auto a=blockOf(box.lo), b=blockOf(last);
    std::vector<Index> result;
    for (int x=a[0];x<=b[0];++x)
    for (int y=a[1];y<=b[1];++y)
    for (int z=a[2];z<=b[2];++z)
        for (const auto& f:db.candidates({x,y,z})) {
            const auto& g=f.face.g;
            bool in=true;
            for (int i=0;i<3;++i) in &= box.lo[i]<=g[i] && g[i]<box.hi[i];
            if (in) result.push_back(g);
        }
    std::sort(result.begin(),result.end());
    result.erase(std::unique(result.begin(),result.end()),result.end());
    return result;
}
} // namespace mapping
