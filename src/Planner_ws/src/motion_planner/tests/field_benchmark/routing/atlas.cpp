#include "routing/atlas.hpp"
#include "frontend/guide.hpp"
#include "geometry/scene.hpp"

namespace forest {
namespace dc = DiffCorridor;

std::optional<Field> jointField(const nav::MapView &map, const nav::Query &query, const Seeds &paths_m) {
    nav::Path vertices;
    for (const auto &path : paths_m) {
        if (path.size() < 2 || path.front() != paths_m.front().front() || path.back() != paths_m.front().back()) {
            return std::nullopt;
        }
        vertices.insert(vertices.end(), path.begin(), path.end());
    }
    if (vertices.empty()) {
        return std::nullopt;
    }

    // 联合包围盒之间的空隙也要枚举风险体素，禁止把未采集的夹层当作自由空间。
    const auto domain = nativeDomain(map, query, vertices);
    const auto obstacles = obstaclesFor(map, query, captureRisks(map, query, domain));
    auto result = dc::generateMultiSeed(paths_m, obstacles, {domain.lower_m, domain.upper_m}, nativeOptions());
    if (!result || !dc::audit(result->corridor, obstacles, dc::AuditMode::DualMultiFace)) {
        return std::nullopt;
    }
    return std::make_shared<const dc::Corridor>(std::move(result->corridor));
}

std::optional<Representatives> channels(const nav::MapView &map, const nav::Query &query,
                                         const Field &field, const nav::Path &primary, double depth_m) {
    if (!field || primary.size() < 2) {
        return std::nullopt;
    }
    auto analysis = dc::analyzeChannels(*field, primary.front(), primary.back(), depth_m);
    if (!analysis) {
        return std::nullopt;
    }

    Representatives result;
    if (analysis->relation == dc::ChannelRelation::Distinct) {
        result.relation = Relation::Distinct;
    } else if (analysis->relation == dc::ChannelRelation::Equivalent) {
        result.relation = Relation::Equivalent;
    }

    // 图证据限于原库代表。简化和后续优化都可能换道，输出仅作初始化。
    for (const auto &channel : analysis->channels) {
        const auto &points = channel.path.points_m;
        if (points.size() < 2 || points.front() != primary.front() || points.back() != primary.back()) {
            continue;
        }
        auto path = simplify(map, query, points);
        if (!path.empty() && std::find(result.paths_m.begin(), result.paths_m.end(), path) == result.paths_m.end()) {
            result.paths_m.push_back(std::move(path));
        }
    }
    return result;
}
}
