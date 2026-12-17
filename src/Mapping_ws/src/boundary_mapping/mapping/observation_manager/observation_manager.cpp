#include "observation_manager.hpp"

namespace mapping {
Evidence ObservationFrame::Tile::at(int i) const {
    const int w=i>>6;
    const uint64_t bit=uint64_t(1)<<(i&63);
    State prior=(was_free[w]&bit) ? State::Free :
                (was_occupied[w]&bit) ? State::Occupied : State::Unknown;
    return {bool(hits[w]&bit),bool(passes[w]&bit),bool(long_passes[w]&bit),prior};
}
void ObservationFrame::reset(Box win,Point o,uint64_t id,uint64_t stamp) {
    for (Block b:active) *tiles[ringAddress(b,dims)]=Tile{};
    active.clear();
    samples.clear();
    built=false;
    box=win; sensor=o; sequence=id; time_ns=stamp;
}
void ObservationFrame::activate(size_t slot,Block b) {
    if (!tiles[slot]) tiles[slot]=std::make_unique<Tile>();
    active.push_back(b);
}
Evidence ObservationFrame::direct(Index g) const {
    if (!inside(box,g)) return {};
    const auto& tile=tiles[ringAddress(blockOf(g),dims)];
    return tile ? tile->at(cellOffset(g)) : Evidence{};
}
void ObservationFrame::buildShadows() const {
    shadows.assign(tiles.size(),Plane{});
    // 从实测端点向后延长至量程或窗口。使用端点坐标，不从格心猜射线。
    for (const auto& sample:samples) {
        const auto p=sample.endpoint;
        Point d{p[0]-sensor[0],p[1]-sensor[1],p[2]-sensor[2]};
        const double length=std::hypot(d[0],d[1],d[2]);
        for (auto& v:d) v/=length;
        walkSegment(box,res,p,d,0.,range-length,nullptr,[&](Index g,double chord) {
            if (chord<min_chord) return;
            const int i=cellOffset(g);
            shadows[ringAddress(blockOf(g),dims)][i>>6]|=uint64_t(1)<<(i&63);
        });
    }
    built=true;
}
Visibility ObservationFrame::visibility(Index g) const {
    if (!inside(box,g)) return Visibility::Outside;
    const Evidence e=direct(g);
    if (e.hit) return Visibility::Hit;
    if (e.qualified) return Visibility::Traversed;
    if (e.crossed) return Visibility::Grazed;
    if (samples.empty()) return Visibility::Unobserved;
    if (!built) buildShadows();
    const int i=cellOffset(g);
    bool shadow=(shadows[ringAddress(blockOf(g),dims)][i>>6]>>(i&63))&1;
    return shadow ? Visibility::Occluded : Visibility::Unobserved;
}
size_t ObservationFrame::payloadBytes() const {
    size_t n=tiles.capacity()*sizeof(tiles[0])+samples.capacity()*sizeof(HitSample)+
             active.capacity()*sizeof(Block)+shadows.capacity()*sizeof(Plane);
    for (const auto& tile:tiles) if (tile) n+=sizeof(Tile);
    return n;
}
ObservationManager::ObservationManager(size_t depth,Index blocks,double r,double max_range,double fraction,Model m) {
    if (depth>8 || !(fraction>=0 && fraction<=1)) throw std::invalid_argument("observation config");
    ring.reserve(depth);
    for (size_t i=0;i<depth;++i) ring.emplace_back(blocks,r,max_range,fraction,m);
}
ObservationFrame* ObservationManager::begin(Box box,Point sensor,uint64_t stamp_ns) {
    if (ring.empty()) return nullptr;
    if (used) head=(head+1)%ring.size();
    used=std::min(used+1,ring.size());
    ring[head].reset(box,sensor,++sequence,stamp_ns);
    return &ring[head];
}
const ObservationFrame* ObservationManager::frame(size_t age) const {
    return age>=used ? nullptr : &ring[(head+ring.size()-age)%ring.size()];
}
size_t ObservationManager::payloadBytes() const {
    size_t bytes=ring.capacity()*sizeof(ObservationFrame);
    for (const auto& f:ring) bytes+=f.payloadBytes();
    return bytes;
}
FrameVotes ObservationManager::votes(Index g) const {
    FrameVotes v;
    for (size_t i=used;i>0;--i) {
        const auto& f=*frame(i-1);
        if (!inside(f.window(),g)) continue;
        ++v.covered;
        const auto e=f.direct(g);
        if (e.hit) {
            ++v.hits;
            v.mixed+=e.crossed;
            v.last_hit_ns=f.stampNs();
        } else if (e.clearVote()) {
            ++v.clear;
            v.last_clear_ns=f.stampNs();
        } else if (e.crossed) ++v.grazed;
    }
    return v;
}
} // namespace mapping
