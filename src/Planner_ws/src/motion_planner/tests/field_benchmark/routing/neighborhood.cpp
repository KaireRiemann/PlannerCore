#include "routing/neighborhood.hpp"

namespace forest {
void EdgeCache::begin(const nav::MapView &map, const nav::Query &body) {
    // 只覆盖一个体素步长的边。接近边界时不能依赖有限位图。
    const auto bounds = map.bounds();
    const double scale_m = std::max(bounds.lower_m.cwiseAbs().maxCoeff(), bounds.upper_m.cwiseAbs().maxCoeff());
    constexpr double guard_units = 128;
    const double guard_m = guard_units * std::numeric_limits<double>::epsilon() * scale_m;
    if (!body.isValid() || body.until_ns < map.stampNs() || body.half_extent_m <= guard_m ||
        body.half_extent_m + guard_m >= map.resolutionM()) {
        throw std::invalid_argument("unsupported graph envelope");
    }

    // 分辨率或机体变化必须全部失效。证据过期、滑窗和风险变化由当前帧位图识别。
    previous_ = std::move(current_);
    current_.clear();
    if (resolution_m_ != map.resolutionM() || half_extent_m_ != body.half_extent_m) {
        previous_.clear();
    }
    resolution_m_ = map.resolutionM();
    half_extent_m_ = body.half_extent_m;
    checks = 0;
    hits = 0;
}

Neighborhood &EdgeCache::visit(const nav::MapView &map, const nav::Query &body,
                                const mapping::planning::GridIndex &center) {
    const Key key{center.x(), center.y(), center.z()};
    auto &star = current_[key];
    constexpr int width = Neighborhood::width;
    constexpr int low = -width / 2;
    constexpr int count = width * width * width;

    // 机体半边长严格小于一个体素，端点偏移为 −1、0、1，故格索引并集为 [−2,1]³。
    for (int bit = 0; bit < count; ++bit) {
        const mapping::planning::GridIndex delta(low + bit % width, low + bit / width % width,
                                                low + bit / (width * width));
        star.free.set(bit, map.inspect(center + delta, body) == mapping::planning::Cell::Free);
    }
    const auto old = previous_.find(key);
    if (old != previous_.end() && old->second.free == star.free) {
        star = old->second;
    }
    return star;
}
}
