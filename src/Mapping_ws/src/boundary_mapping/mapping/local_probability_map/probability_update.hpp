#pragma once
#include "global_history_map/block_hash.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace history {
// One active local tile, one batch. Input events are already ray-traced.
// A positive counter contains hits. A negative counter contains misses only.
// A later hit supersedes all preceding misses in the same batch.
struct Model {
    float low, free_limit, occ_limit, high, hit, miss;
    State classify(float l) const {
        return l < free_limit ? State::Free :
               l >= occ_limit ? State::Occupied : State::Unknown;
    }
    float posterior(float old,int32_t votes) const {
        const float increment=votes>0 ? votes*hit : (-votes)*miss;
        return std::clamp(old+increment,low,high);
    }
};

class HitPriorityBatch {
    Model m;
    std::array<int32_t,4096> count{};
    std::array<uint64_t,64> touched{};
    uint64_t words=0;
    void mark(int i) {
        touched[i/64]|=uint64_t(1)<<(i%64);
        words|=uint64_t(1)<<(i/64);
    }
public:
    explicit HitPriorityBatch(Model model):m(model) {
        if (!(std::isfinite(m.low) && std::isfinite(m.high) &&
              m.low<m.free_limit && m.free_limit<m.occ_limit && m.occ_limit<=m.high &&
              std::isfinite(m.hit) && m.hit>0 && std::isfinite(m.miss) && m.miss<0))
            throw std::invalid_argument("model");
    }
    // The local log odds L must be frozen for this batch, clamped and finite.
    bool add(int i, bool hit, float L) {
        int32_t& c=count.at(i);
        if (!hit && (c>0 || L==m.low)) return false;
        if (!c) mark(i);
        if (hit) {
            if (c==std::numeric_limits<int32_t>::max()) throw std::overflow_error("hits");
            c=c>0 ? c+1 : 1;
        } else {
            if (c==-std::numeric_limits<int32_t>::max()) throw std::overflow_error("misses");
            --c;
        }
        return true;
    }
    // Callback receives all local class changes, including uncertain transitions.
    // Apply historical confirmation policy separately, before History::commit.
    template<class Callback>
    int flush(std::array<float,4096>& L, Callback on_change) {
        int visited=0;
        while (words) {
            int w=__builtin_ctzll(words);
            while (touched[w]) {
                int i=w*64+__builtin_ctzll(touched[w]);
                int c=count[i];
                State before=m.classify(L[i]);
                L[i]=m.posterior(L[i],c);
                State after=m.classify(L[i]);
                if (before!=after) on_change(i,before,after);
                ++visited;
                count[i]=0; touched[w]&=touched[w]-1;
            }
            words&=words-1;
        }
        return visited;
    }
};
} // namespace history
