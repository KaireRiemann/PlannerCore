#include "runtime/ciri.hpp"
#include <iostream>
#include "planning/flight.hpp"

namespace forest {
void addControl(const nav::MapView &map, const nav::Query &body, const Guide &guide, Scene &scene) {
    using Milliseconds = std::chrono::duration<double, std::milli>;
    nav::Route route;
    route.raw_m = guide.raw_m;
    route.guide_m = guide.points_m;
    const nav::SearchOptions search;
    const auto begin = nav::Clock::now();
    for (std::size_t row = 1; row < guide.points_m.size(); ++row) {
        auto cell = map.inflatePolytope(guide.points_m[row - 1], guide.points_m[row],
                                         search.expansion_m, body, search.ciri_iterations);
        if (!cell) {
            scene.ciri_ms = Milliseconds(nav::Clock::now() - begin).count();
            return;
        }
        route.regions.push_back(std::move(*cell));
    }
    scene.ciri_ms = Milliseconds(nav::Clock::now() - begin).count();
    scene.bound = prepare(route, workspace(map, body), Mode::Hull);

    // 已有凸域时才额外测量导入开销，绑定方法不承担这项成本。
    const auto start = nav::Clock::now();
    try {
        scene.imported = buildField(map, body, route);
    } catch (const std::runtime_error &error) {
        std::cerr << "import " << error.what() << '\n';
    }
    scene.import_ms = Milliseconds(nav::Clock::now() - start).count();
}
}
