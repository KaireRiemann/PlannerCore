#include "io/replay.hpp"
#include "planning/flight.hpp"
#include <sstream>
#include "runtime/quality.hpp"
#include "runtime/ablation.hpp"
#include <iomanip>
#include <iostream>
#include <cstdlib>

namespace forest {
namespace {
using Milliseconds = std::chrono::duration<double, std::milli>;
constexpr int headings = 24;
constexpr int repetitions = 8;
constexpr std::array modes{Mode::Hull, Mode::Sample, Mode::Field, Mode::Compact};

/** @brief 将实验组映射到稳定的表格键。
 * @param mode 位置约束方案。
 * @return 静态只读名称，非法组抛异常。
 */
const char *name(Mode mode) {
    switch (mode) {
        case Mode::Hull: return "hull";
        case Mode::Sample: return "sample";
        case Mode::Field: return "field";
        case Mode::Compact: return "compact";
    }
    throw std::invalid_argument("unknown mode");
}

/** @brief 在线同源的路径搜索与 CIRI 膨胀，保留实际局部终点。
 * @param map 冻结地图。
 * @param query 搜索包络和证据时刻。
 * @param origin 世界系起点（米）。
 * @param goal 世界系远期目标（米）。
 * @return 有连续走廊的路线，搜索或构建失败返回空。
 */
std::optional<nav::Route> findRoute(const nav::MapView &map, const nav::Query &query,
                                   const nav::Position &origin, const nav::Position &goal) {
    const auto path = nav::search(map, query, origin, goal, {}, nav::Clock::time_point::max());
    if (!path) {
        return std::nullopt;
    }
    nav::Route route;
    route.raw_m = path->points_m;
    route.final = path->final;
    route.expanded = path->expanded;
    if (!nav::buildCorridor(map, query, {}, route, nav::Settings{}.half_extent_m)) {
        return std::nullopt;
    }
    return route;
}

/** @brief 共用一次搜索和导引，预热后轮换顺序，逐轮独立建场计时。
 * @param map 只读快照。
 * @param query 机体包络及证据时刻。
 * @param route 同一世界系折线和 CIRI 走廊。
 * @param prefix 共用的帧、任务与前端统计列。
 */
void compare(const nav::MapView &map, const nav::Query &query, const nav::Route &route,
             const std::string &prefix) {
    const auto inset = nav::Position::Constant(query.half_extent_m);
    const auto bounds = map.bounds();
    const nav::Box workspace{bounds.lower_m + inset, bounds.upper_m - inset};
    const auto bound = prepare(route, workspace, Mode::Hull);
    const auto unbound_problem = prepare(route, workspace, Mode::Field);
    const auto compact = prepare(route, workspace, Mode::Compact);
    const opt::SolveOptions options;
    const opt::Coordinates shared(bound, options.minimum_s, options.scales);
    const opt::Coordinates reduced(compact, options.minimum_s, options.scales);

    // 同一轮共享一次导入，失败只阻断依赖场的组，保留绑定结果。
    for (int round = 0; round <= repetitions; ++round) {
        Field field;
        const auto begin = nav::Clock::now();
        try {
            field = buildField(map, query, route);
        } catch (const std::runtime_error &error) {
            std::cerr << prefix << error.what() << '\n';
        }
        const double atlas_ms = Milliseconds(nav::Clock::now() - begin).count();
        for (std::size_t slot = 0; slot < modes.size(); ++slot) {
            const Mode mode = modes[(slot + round) % modes.size()];
            const bool unbound = mode == Mode::Field || mode == Mode::Compact;
            const auto &full = unbound ? unbound_problem : bound;
            const auto &problem = mode == Mode::Compact ? compact : full;
            const auto &coordinates = mode == Mode::Compact ? reduced : shared;
            if (unbound && !field) {
                if (round > 0) {
                    std::cout << prefix << round << ',' << name(mode) << ',' << atlas_ms
                              << ",,,,,,,,,,no_field,,,,,,,,,,\n";
                }
                continue;
            }

            // 地图复查与质量诊断在计时区间外，预热轮不入表。
            const auto trial = solve(problem, coordinates, mode, field);
            if (round == 0) {
                continue;
            }
            const auto &record = trial.solution;
            std::cout << prefix << round << ',' << name(mode) << ',' << (unbound ? atlas_ms : 0)
                      << ',' << problem.corridors.size() << ',' << trial.solve_ms << ',' << trial.verify_ms
                      << ',' << record.iterations << ',' << record.evaluations << ',' << record.checks
                      << ',' << trial.field_checks << ',' << trial.field_passes << ','
                      << opt::stopName(record.stop) << ',';
            writeQuality(std::cout, trial, bound, map, query);
        }
    }
}

/** @brief 对固定扫描帧发起均匀方位请求，按在线规则回退到物理尺寸。
 * @param frame 录包中从一开始的扫描编号。
 * @param map 当前快照，调用期借用。
 * @param origin 世界系激光原点（米）。
 * @param stage_two 启用第二阶段去重消融，要求基准前端完全重现。
 */
void benchmark(int frame, const nav::MapView &map, const nav::Position &origin, bool stage_two) {
    const nav::Settings settings;
    const auto age_ns = static_cast<std::uint64_t>(settings.evidence_s * nav::ns_per_s);
    const nav::Query body{map.stampNs(), age_ns, settings.half_extent_m};
    constexpr double target_m = 9;
    std::vector<nav::Path> guides;
    for (int ray = 0; ray < headings; ++ray) {
        const double angle_rad = ray * 2 * std::acos(-1.0) / headings;
        const nav::Position direction(std::cos(angle_rad), std::sin(angle_rad), 0);
        const nav::Position goal = origin + target_m * direction;
        auto query = body;
        query.half_extent_m += settings.search_margin_m;
        const auto begin = nav::Clock::now();
        auto route = findRoute(map, query, origin, goal);
        const bool fallback = !route;
        if (fallback) {
            route = findRoute(map, body, origin, goal);
        }
        const double front_ms = Milliseconds(nav::Clock::now() - begin).count();

        // 无走廊时只写一次公共失败，不能作为任何后端的独立失败。
        std::ostringstream prefix;
        prefix << frame << ',' << ray << ',' << front_ms << ',' << fallback << ',';
        if (stage_two && !route) {
            throw std::runtime_error("stage one route set changed");
        }
        if (!route) {
            std::cout << prefix.str() << ",,,,,,,,,,,,,,,,no_route,,,,,,,,,,\n";
            continue;
        }
        prefix << route->final << ',' << (route->guide_m.back() - origin).norm() << ','
               << route->regions.size() << ',';
        // 同帧同折线按逐点相等归为同一任务，在统计中消除方向聚集的重复权重。
        const auto match = std::find(guides.begin(), guides.end(), route->guide_m);
        const auto index = std::distance(guides.begin(), match);
        if (match == guides.end()) {
            guides.push_back(route->guide_m);
        } else if (stage_two) {
            continue;
        }
        prefix << index << ',';
        if (stage_two) {
            ablate(map, body, *route, prefix.str(), ray);
        } else {
            compare(map, body, *route, prefix.str());
        }
    }
}
}
}

/** @brief 独立离线入口，仅将逐轮结果输出到标准输出。
 * @param argc 程序名、扫描文件及可选的第二阶段开关。
 * @param argv 调用期借用的非空参数表。
 * @return 成功为零，输入或执行错误返回非零。
 */
int main(int argc, char **argv) {
    constexpr int expected_arguments = 2;
    constexpr int option_index = expected_arguments;
    const bool stage_two = argc == expected_arguments + 1 && std::string(argv[option_index]) == "--stage2";
    if (argc != expected_arguments && !stage_two) {
        std::cerr << "usage: forest_field SCANS [--stage2]\n";
        return EXIT_FAILURE;
    }
    try {
        std::cout << std::setprecision(12)
                  << "frame,ray,front_ms,fallback,final,chord_m,cells,guide,round,mode,";
        if (stage_two) {
            std::cout << "ciri_ms,atlas_ms,field_cells,";
        } else {
            std::cout << "atlas_ms,pieces,";
        }
        std::cout << "solve_ms,verify_ms,iterations,evaluations,checks,field_checks,field_passes,stop,";
        if (stage_two) {
            std::cout << "reject,convex,recursive,reused,leaves,violations,unresolved,deferred,replayed,"
                         "metric_ms,active,updates,metric_reject,builds,fallbacks,";
        }
        std::cout << "status,best_step,duration_s,length_m,snap,physical,peak_v,peak_a,peak_j,extra_m,outside_m\n";
        constexpr int scan_index = 1;
        forest::replay(argv[scan_index], [stage_two](int frame, const auto &map, const auto &origin) {
            forest::benchmark(frame, map, origin, stage_two);
        });
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
