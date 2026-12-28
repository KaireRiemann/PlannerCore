#include "runtime/experiment.hpp"
#include <cstdlib>
#include <iostream>
#include "planning/flight.hpp"

namespace forest {
namespace {
using Milliseconds = std::chrono::duration<double, std::milli>;

/** @brief 仅在对照模式从固定折线逐弦膨胀，单侧失败不影响其他求解。
 * @param map 本轮地图。
 * @param body 原始机体尺寸与证据时刻。
 * @param guide 公共搜索结果，单位米。
 * @param[in,out] scene 对照组构造结果及毫秒计时。
 */
void addControl(const nav::MapView &map, const nav::Query &body, const Guide &guide, Scene &scene) {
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
}

/** @brief 显式接入 CIRI 构造器，与同轮原生结果配对。
 * @param argc 程序名及扫描文件。
 * @param argv 调用期借用的非空参数表。
 * @return 完成返回零，参数或回放失败返回非零。
 */
int main(int argc, char **argv) {
    constexpr int scan_index = 1;
    if (argc != scan_index + 1) {
        std::cerr << "usage: forest_compare SCANS\n";
        return EXIT_FAILURE;
    }
    return forest::runExperiment(argv[scan_index], forest::Experiment::Compare, forest::addControl);
}
