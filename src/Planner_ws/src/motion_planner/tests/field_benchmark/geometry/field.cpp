#include "geometry/field.hpp"
#include <DiffCorridorAtlas.hpp>
#include <set>

namespace forest {
namespace dc = DiffCorridor;
namespace atlas = dc::atlas;
namespace {

/** @brief 在凸域外盒周围枚举全部非空闲格，按世界中心去重，越窗时拒绝。
 * @param map 冻结的单层地图。
 * @param query 物理机体尺寸与证据期限。
 * @param region 已按同一规格构建的参考点凸域。
 * @param[in,out] risks 所有已访问风险格的世界中心（米）。
 */
void collect(const nav::MapView &map, const nav::Query &query, const nav::Polytope &region,
             std::set<std::array<double, 3>> &risks) {
    // 比机体多枚举一圈体素，覆盖闭格接触，窗口外由域边界约束。
    const auto bounds = map.bounds();
    const auto pad = nav::Position::Constant(query.half_extent_m + map.resolutionM());
    const auto first = map.locate((region.bounds.lower_m - pad).cwiseMax(bounds.lower_m)).value();
    const auto last = map.locate((region.bounds.upper_m + pad).cwiseMin(
        (bounds.upper_m.array() - map.resolutionM() / 2).matrix())).value();
    for (int z = first.z(); z <= last.z(); ++z) {
        for (int y = first.y(); y <= last.y(); ++y) {
            for (int x = first.x(); x <= last.x(); ++x) {
                const mapping::planning::GridIndex index(x, y, z);
                if (map.inspect(index, query) == mapping::planning::Cell::Free) {
                    continue;
                }
                const auto center = map.center(index).value();
                risks.insert({center.x(), center.y(), center.z()});
            }
        }
    }
}
}

Field buildField(const nav::MapView &map, const nav::Query &query, const nav::Route &route) {
    // 外盒与单位外法向保持原始符号，未知、过期和占据格同等禁止。
    std::set<std::array<double, 3>> risks;
    std::vector<atlas::Polytope> cover;
    for (const auto &region : route.regions) {
        collect(map, query, region, risks);
        auto cell = atlas::Polytope::box({region.bounds.lower_m, region.bounds.upper_m});
        for (const auto &cut : region.cuts) {
            cell.faces.push_back({cut.normal, cut.limit_m});
        }
        cover.push_back(std::move(cell));
    }

    // 机体是轴对齐立方体，以 Minkowski 和扩张风险格一次，关闭额外球膨胀。
    const auto radius = nav::Position::Constant(map.resolutionM() / 2 + query.half_extent_m);
    std::vector<dc::Aabb> boxes;
    for (const auto &center : risks) {
        const Eigen::Map<const nav::Position> point(center.data());
        boxes.push_back({point - radius, point + radius});
    }
    const auto obstacles = dc::ObstacleMap::fromBoxes(boxes);
    if (!obstacles) {
        throw std::runtime_error("obstacles");
    }
    atlas::Options options;
    options.robot_radius_m = 0;
    options.safety_margin_m = 0;
    options.certificate_margin_m = 0;
    const auto inset = nav::Position::Constant(query.half_extent_m);
    const auto bounds = map.bounds();
    const atlas::Domain domain{atlas::Polytope::box({bounds.lower_m + inset, bounds.upper_m - inset})};
    const auto space = atlas::Atlas::fromCover(domain, *obstacles, cover, options);
    if (!space || space->nodes().empty()) {
        throw std::runtime_error("atlas");
    }

    // 保留每个非冗余凸体，用对应原始保护弦组装，不经 topK 换路。
    std::vector<atlas::Channel> channels;
    for (std::size_t id = 0; id < space->nodes().size(); ++id) {
        const auto source = space->nodes()[id].source;
        auto &channel = channels.emplace_back();
        channel.nodes.push_back(id);
        channel.points_m = {route.guide_m.at(source), route.guide_m.at(source + 1)};
    }
    auto result = space->corridor(channels, *obstacles);
    if (!result) {
        throw std::runtime_error("assembly");
    }
    return std::make_shared<const dc::Corridor>(std::move(*result));
}
}
