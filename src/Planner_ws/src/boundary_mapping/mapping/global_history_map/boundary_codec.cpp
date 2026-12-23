#include "boundary_codec.hpp"
#include <algorithm>
namespace history {
using S = State;
S Column::get(int z) const {
    const unsigned bit=1u<<z;
    return free&bit ? S::Free : occupied&bit ? S::Occupied : S::Unknown;
}
void Column::set(int z, S s) {
    const unsigned bit=1u<<z;
    free=(free & ~bit) | (s==S::Free ? bit : 0);
    occupied=(occupied & ~bit) | (s==S::Occupied ? bit : 0);
}

// Header = most frequent z=0 state. Then sorted LE16 (column:8,z:4,new:2,00:2).
Bytes pack(const Tile& t) {
    int freq[3]={};
    for (const auto& c:t) {
        if (c.free & c.occupied) throw std::invalid_argument("overlap");
        ++freq[int(c.get(0))];
    }
    int seed=int(std::max_element(freq,freq+3)-freq);
    Bytes data{uint8_t(seed)}, groups{uint8_t(0x80|seed)};
    for (int i=0;i<N*N;++i) {
        const Column c=t[i];
        bool new_group=i==0 || c.free!=t[i-1].free || c.occupied!=t[i-1].occupied;
        if (new_group) {
            int end=i;
            while (end+1<N*N && c.free==t[end+1].free && c.occupied==t[end+1].occupied)
                ++end;
            groups.push_back(uint8_t(end));
        }
        uint16_t changes=((c.free ^ (c.free<<1)) | (c.occupied ^ (c.occupied<<1))) & 0xfffe;
        if (int(c.get(0))!=seed) changes |= 1;
        if (new_group) groups.push_back(uint8_t(__builtin_popcount(changes)));
        while (changes) {
            int z=__builtin_ctz(changes);
            auto event=uint8_t((z<<4) | (int(c.get(z))<<2));
            if (new_group) groups.push_back(event);
            data.push_back(event);
            data.push_back(uint8_t(i));
            changes &= changes-1;
        }
    }
    if (groups.size()<data.size()) return groups;
    return data;
}
Tile unpack(const Bytes& data) {
    if (data.empty() || (data[0]&127)>2)
        throw std::runtime_error("invalid header");
    Tile t{};
    Column base;
    if (S(data[0]&127)==S::Free) base.free=0xffff;
    if (S(data[0]&127)==S::Occupied) base.occupied=0xffff;
    auto apply=[](Column& c,uint8_t event) {
        int z=event>>4, s=(event>>2)&3;
        if ((event&3) || s>2 || int(c.get(z))==s)
            throw std::runtime_error("invalid transition");
        unsigned mask=(0xffffu<<z)&0xffff;
        c.free=(c.free&~mask) | (s==1 ? mask : 0);
        c.occupied=(c.occupied&~mask) | (s==2 ? mask : 0);
    };
    if (data[0]&128) {
        int first=0;
        for (size_t k=1;k<data.size();) {
            int end=data.at(k++), n=data.at(k++);
            if (first>end || n>N) throw std::runtime_error("invalid group");
            Column c=base;
            int last=-1;
            while (n--) {
                auto event=data.at(k++);
                if ((event>>4)<=last) throw std::runtime_error("unsorted group");
                last=event>>4;
                apply(c,event);
            }
            std::fill(t.begin()+first,t.begin()+end+1,c);
            first=end+1;
        }
        if (first!=N*N) throw std::runtime_error("incomplete group");
    } else {
        if (data.size()%2==0) throw std::runtime_error("invalid length");
        t.fill(base);
        int last=-1;
        for (size_t k=1;k<data.size();k+=2) {
            int i=data[k+1], pos=N*i+(data[k]>>4);
            if (pos<=last) throw std::runtime_error("unsorted events");
            last=pos;
            apply(t[i],data[k]);
        }
    }
    return t;
}
} // namespace history
