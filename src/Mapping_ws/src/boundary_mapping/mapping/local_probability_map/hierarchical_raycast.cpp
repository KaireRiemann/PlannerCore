#include "raycast.hpp"
#include "ray_extent.hpp"
#include <chrono>
#include <numeric>

namespace mapping {
namespace {
enum class Mode { Direct, Block, Saturated, RegisterHits, SortedPasses };

template<Mode mode>
void cast(RollingBuffer& coarse,RollingBuffer& fine,const Config& cfg,
          Point o,Point p,Stats& stats,Stats& near,uint32_t sequence) {
    auto hit=[&](RollingBuffer& grid,[[maybe_unused]] Index g,Stats& st) {
        if constexpr (mode==Mode::Direct) grid.add(g,&p,0.,st);
        else if constexpr (mode!=Mode::SortedPasses) grid.stageHit(g,p,sequence,st);
        if constexpr (mode!=Mode::RegisterHits) ++st.hits;
    };
    auto pass=[&](RollingBuffer& grid,Index g,double chord,Stats& st) {
        if constexpr (mode==Mode::Direct) grid.add(g,nullptr,chord,st);
        else if constexpr (mode==Mode::Block) grid.stagePass<RayUpdates::Block>(g,chord,sequence,st);
        else if constexpr (mode==Mode::Saturated) grid.stagePass<RayUpdates::Saturated>(g,chord,sequence,st);
        else grid.stagePass<RayUpdates::Sorted>(g,chord,sequence,st);
    };
    Point d{p[0]-o[0],p[1]-o[1],p[2]-o[2]};
    const double len=std::hypot(d[0],d[1],d[2]);
    if (!std::isfinite(len) || len<=cfg.blind) return;
    for (auto& v:d) v/=len;
    const double r=cfg.resolution,h=r*0.5;
    const Extent outer=clip(coarse,o,d,p,len,cfg.range,r);
    if (outer.end<=cfg.blind) return;
    if constexpr (mode!=Mode::RegisterHits) ++stats.rays;
    if (outer.hit) hit(coarse,outer.target,stats);
    const Extent inner=clip(fine,o,d,p,len,cfg.range,h);
    if (inner.end<=cfg.blind) {
        if constexpr (mode==Mode::RegisterHits) return;
        // 盲区已覆盖本方向的整个细窗。
        walkSegment(coarse.window(),r,o,d,cfg.blind,outer.end,outer.hit ? &outer.target : nullptr,
                    [&](Index g,double chord){ pass(coarse,g,chord,stats); });
        return;
    }
    if constexpr (mode!=Mode::RegisterHits) ++near.rays;
    if (inner.hit) hit(fine,inner.target,near);
    if constexpr (mode==Mode::RegisterHits) return;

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
        if (next>t) pass(fine,child,std::min(next,inner.end)-t,near);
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
                pass(coarse,parent,exit-enter,stats);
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
            pass(coarse,parent,std::min(exit,outer.end)-enter,stats);
            ++stats.near_parent_passes;
        }
        if (exit>=outer.end) return;
        advanceParent();
    }
    while (inside(coarse.window(),parent) && !(outer.hit && parent==outer.target)) {
        if (exit>enter) pass(coarse,parent,std::min(exit,outer.end)-enter,stats);
        if (exit>=outer.end) return;
        advanceParent();
    }
}
// 同原点射线按立方体投影分桶。长短不同但同向的射线共享近场访问路径。
constexpr unsigned Side=8, Buckets=6*Side*Side;
unsigned directionBucket(Point o,Point p) {
    const Point d{p[0]-o[0],p[1]-o[1],p[2]-o[2]};
    if (!std::isfinite(d[0]) || !std::isfinite(d[1]) || !std::isfinite(d[2])) return 0;
    int a=std::abs(d[1])>std::abs(d[0]) ? 1 : 0;
    if (std::abs(d[2])>std::abs(d[a])) a=2;
    if (!d[a]) return 0;
    auto bin=[&](int axis) {
        const double u=d[axis]/std::abs(d[a]);
        return std::min(Side-1,unsigned((u+1)*(Side/2)));
    };
    return (2*a+(d[a]<0))*Side*Side+bin((a+1)%3)*Side+bin((a+2)%3);
}
} // namespace

void raycastHierarchical(RollingBuffer& coarse,RollingBuffer& fine,const Config& cfg,
                         Point o,Point p,Stats& stats,Stats& near) {
    cast<Mode::Direct>(coarse,fine,cfg,o,p,stats,near,0);
}

/** @brief 对同一采样帧执行分层遍历，保持每层独立的命中优先语义。
 * @param[in,out] coarse 已开启观测帧的粗窗，调用期间单写。
 * @param[in,out] fine 同一时刻的半格宽细窗，边界与父格对齐。
 * @param config 已验证的地图参数。
 * @param sensor_m 帧采样时传感器世界坐标（米）。
 * @param cloud 世界系端点（米），借用至本次调用结束。
 * @param[in,out] stats 粗层与调度统计。
 * @param[in,out] near 细层统计。
 */
void castScan(RollingBuffer &coarse, RollingBuffer &fine, const Config &config, Point sensor_m,
              const std::vector<Point> &cloud, Stats &stats, Stats &near) {
    // 超过暂存字容量时整帧回退，禁止混用两种计数池。
    if (config.ray_updates == RayUpdates::Direct || cloud.size() > RollingBuffer::max_batch_rays) {
        for (auto endpoint : cloud) {
            raycastHierarchical(coarse, fine, config, sensor_m, endpoint, stats, near);
        }
        return;
    }
    if (config.ray_updates == RayUpdates::Saturated) {
        for (auto endpoint : cloud) {
            cast<Mode::Saturated>(coarse, fine, config, sensor_m, endpoint, stats, near, 0);
        }
        return;
    }

    // 固定和补位共用硬件检查；不支持时使用同样保持原序的块内计数。
    if (requestsSimd(config.ray_updates) && simdAvailable()) {
        castSimd(coarse, fine, config, sensor_m, cloud, stats, near);
        return;
    }
    if (config.ray_updates == RayUpdates::Block || requestsSimd(config.ray_updates)) {
        for (auto endpoint : cloud) {
            cast<Mode::Block>(coarse, fine, config, sensor_m, endpoint, stats, near, 0);
        }
        return;
    }
    // 首个端点决定阴影和亚体素样本。先按原序登记所有命中，只重排穿越。
    const auto start = std::chrono::steady_clock::now();
    std::array<uint32_t, Buckets> cursor{};
    std::vector<uint16_t> keys(cloud.size());
    std::vector<uint32_t> order(cloud.size());
    for (uint32_t index = 0; index < cloud.size(); ++index) {
        cast<Mode::RegisterHits>(coarse, fine, config, sensor_m, cloud[index], stats, near, index);
        keys[index] = directionBucket(sensor_m, cloud[index]);
        ++cursor[keys[index]];
    }
    std::exclusive_scan(cursor.begin(), cursor.end(), cursor.begin(), 0u);
    for (uint32_t index = 0; index < cloud.size(); ++index) {
        order[cursor[keys[index]]++] = index;
    }
    stats.sorted_rays = order.size();
    stats.scratch_bytes +=
        keys.capacity() * sizeof(uint16_t) + order.capacity() * sizeof(uint32_t) + sizeof(cursor);
    stats.sort_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
    for (uint32_t index : order) {
        cast<Mode::SortedPasses>(coarse, fine, config, sensor_m, cloud[index], stats, near, index);
    }
}
} // namespace mapping
