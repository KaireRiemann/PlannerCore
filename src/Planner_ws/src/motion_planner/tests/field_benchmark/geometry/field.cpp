#include "geometry/scene.hpp"
#include <DiffCorridorAtlas.hpp>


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
void collect(const nav::MapView &map, const nav::Query &query, const nav::Box &region,
             RiskSet &risks) {
    // 比机体多枚举一圈体素，覆盖闭格接触，窗口外由域边界约束。
    const auto bounds = map.bounds();
    const auto pad = nav::Position::Constant(query.half_extent_m + map.resolutionM());
    const auto first = map.locate((region.lower_m - pad).cwiseMax(bounds.lower_m)).value();
    const auto last = map.locate((region.upper_m + pad).cwiseMin(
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

RiskSet captureRisks(const nav::MapView &map, const nav::Query &query, const nav::Box &domain) {
    RiskSet risks;
    collect(map, query, domain, risks);
    return risks;
}

/** @brief 将已去重的非空闲格转换为膨胀实体索引。
 * @param map 固定分辨率地图。
 * @param query 世界系机体半边长（米）。
 * @param risks 世界格心集合（米）。
 * @return 自持有的实体索引，构造失败抛异常。
 */
dc::ObstacleMap obstaclesFor(const nav::MapView &map, const nav::Query &query,
                             const RiskSet &risks) {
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
    return *obstacles;
}

Field buildField(const nav::MapView &map, const nav::Query &query, const nav::Route &route) {
    // 外盒与单位外法向保持原始符号，未知、过期和占据格同等禁止。
    RiskSet risks;
    std::vector<atlas::Polytope> cover;
    for (const auto &region : route.regions) {
        collect(map, query, region.bounds, risks);
        auto cell = atlas::Polytope::box({region.bounds.lower_m, region.bounds.upper_m});
        for (const auto &cut : region.cuts) {
            cell.faces.push_back({cut.normal, cut.limit_m});
        }
        cover.push_back(std::move(cell));
    }

    const auto obstacles = obstaclesFor(map, query, risks);
    atlas::Options options;
    options.robot_radius_m = 0;
    options.safety_margin_m = 0;
    options.certificate_margin_m = 0;
    const auto inset = nav::Position::Constant(query.half_extent_m);
    const auto bounds = map.bounds();
    const atlas::Domain domain{atlas::Polytope::box({bounds.lower_m + inset, bounds.upper_m - inset})};
    const auto space = atlas::Atlas::fromCover(domain, obstacles, cover, options);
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
    auto result = space->corridor(channels, obstacles);
    if (!result) {
        throw std::runtime_error("assembly");
    }
    return std::make_shared<const dc::Corridor>(std::move(*result));
}

nav::Box nativeDomain(const nav::MapView &map, const nav::Query &query, const nav::Path &guide_m) {
    if (guide_m.size() < 2) {
        throw std::invalid_argument("empty guide");
    }

    // 用引导包围盒加同一扩张长度确定计算域。禁止把未枚举的窗口外空间当作已知自由区。
    nav::Box domain{guide_m.front(), guide_m.front()};
    for (const auto &point : guide_m) {
        domain.lower_m = domain.lower_m.cwiseMin(point);
        domain.upper_m = domain.upper_m.cwiseMax(point);
    }
    const nav::SearchOptions search;
    const auto pad = nav::Position::Constant(search.expansion_m);
    const auto inset = nav::Position::Constant(query.half_extent_m);
    const auto bounds = map.bounds();
    domain.lower_m = (domain.lower_m - pad).cwiseMax(bounds.lower_m + inset);
    domain.upper_m = (domain.upper_m + pad).cwiseMin(bounds.upper_m - inset);
    return domain;
}

dc::GenerationOptions nativeOptions() {
    const nav::SearchOptions search;

    // 保持相同的保护边、名义视野和一次膨胀，原生生成保留默认侧向探索。
    dc::GenerationOptions options;
    options.local_range_m = search.expansion_m;
    options.local_progress_m = search.edge_m;
    options.robot_radius_m = 0;
    options.safety_margin_m = 0;
    options.certificate_margin_m = 0;
    return options;
}

Field generateField(const nav::MapView &map, const nav::Query &query, const nav::Path &guide_m) {
    const auto domain = nativeDomain(map, query, guide_m);
    const auto obstacles = obstaclesFor(map, query, captureRisks(map, query, domain));

    // 只接受经过实体地图复审的原生生成结果。
    auto result = dc::generate(guide_m, obstacles, {domain.lower_m, domain.upper_m}, nativeOptions());
    if (!result) {
        throw std::runtime_error(result.status().message);
    }
    if (!dc::audit(result->corridor, obstacles, dc::AuditMode::DualMultiFace)) {
        throw std::runtime_error("native audit");
    }
    return std::make_shared<const dc::Corridor>(std::move(result->corridor));
}

std::size_t cellCount(const Field &field) {
    return field ? field->cellCount() : 0;
}
}
