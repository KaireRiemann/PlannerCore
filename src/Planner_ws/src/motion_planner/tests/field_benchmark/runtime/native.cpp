#include "certification/schedule.hpp"
#include "frontend/guide.hpp"
#include "io/replay.hpp"
#include "planning/flight.hpp"
#include "runtime/quality.hpp"
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace forest {
namespace {
using Milliseconds = std::chrono::duration<double, std::milli>;
enum class Experiment { Native, Compare, Fixed };
enum class Source { Native, Hull, Imported };

struct Arm {
    const char *name;
    Source source;
    Metric metric;
    bool trust = false;
    bool stable_exit = true;
    int evaluations = opt::Budget{}.evaluations;

    /** @brief 检查静态实验表，拒绝无场的曲率请求。
     * @return 名称和几何来源可供该策略使用时为真。
     */
    bool isValid() const {
        return name && *name && evaluations > 0 && (source != Source::Hull || metric == Metric::Coupled);
    }
};

const Arm baseline{"native", Source::Native, Metric::Coupled};
const std::array arms{
    baseline,
    Arm{"single", Source::Native, Metric::Analytic},
    Arm{"multi", Source::Native, Metric::Woodbury},
    Arm{"trust", Source::Native, Metric::Coupled, true},
    Arm{"single_trust", Source::Native, Metric::Analytic, true},
    Arm{"multi_trust", Source::Native, Metric::Woodbury, true},
    Arm{"native_long", Source::Native, Metric::Coupled, false, false},
    Arm{"multi_long", Source::Native, Metric::Woodbury, false, false},
    Arm{"trust_long", Source::Native, Metric::Coupled, true, false},
    Arm{"multi_trust_long", Source::Native, Metric::Woodbury, true, false},
    Arm{"hull", Source::Hull, Metric::Coupled},
    Arm{"imported", Source::Imported, Metric::Coupled},
    Arm{"imported_multi", Source::Imported, Metric::Woodbury, true}
};

// 第二阶段原生耦合求解器的评估次数中位数取整到十次，统一限制所有步长策略。
constexpr int short_budget = 160;
const std::array fixed_arms{
    Arm{"native_fixed", Source::Native, Metric::Coupled, false, false, short_budget},
    Arm{"single_fixed", Source::Native, Metric::Analytic, false, false, short_budget},
    Arm{"multi_fixed", Source::Native, Metric::Woodbury, false, false, short_budget},
    Arm{"trust_fixed", Source::Native, Metric::Coupled, true, false, short_budget},
    Arm{"single_trust_fixed", Source::Native, Metric::Analytic, true, false, short_budget},
    Arm{"multi_trust_fixed", Source::Native, Metric::Woodbury, true, false, short_budget}
};

struct Scene {
    Field native;
    Field imported;
    std::optional<Problem> bound;
    double native_ms = 0;
    double ciri_ms = 0;
    double import_ms = 0;

    /** @brief 检查计时和导入来源，允许不同前端独立失败。
     * @return 计时非负且已有导入场时一定有相应的绑定问题。
     */
    bool isValid() const {
        return native_ms >= 0 && ciri_ms >= 0 && import_ms >= 0 && (!imported || bound);
    }
};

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

/** @brief 构造原生几何，独立运行时不需要对照组输入。
 * @param map 只读冻结地图。
 * @param body 机体包络与当前证据时间。
 * @param guide 世界系引导。
 * @param[in,out] scene 仅更新原生场与计时。
 */
void addNative(const nav::MapView &map, const nav::Query &body, const Guide &guide, Scene &scene) {
    const auto start = nav::Clock::now();
    try {
        scene.native = generateField(map, body, guide.points_m);
    } catch (const std::runtime_error &error) {
        std::cerr << "native " << error.what() << '\n';
    }
    scene.native_ms = Milliseconds(nav::Clock::now() - start).count();
}

/** @brief 独立重放最终候选，参考算法不得拒绝已发布的任何场解。
 * @param problem 本轮解绑硬问题。
 * @param field 同一场。
 * @param trial 已验证候选。
 */
void crossCheck(const Problem &problem, const Field &field, const Trial &trial) {
    const auto &best = *trial.solution.best;
    const auto &state = best.physical;
    Problem::Curve curve;
    curve.generate(state.points_m, problem.head, problem.tail, state.durations_s);
    Trial audit;
    Schedule verifier(problem, field, {}, 0, audit);
    verifier.accept({}, state, best.terms, curve);
    if (audit.field_passes != 1) {
        throw std::runtime_error("independent proof disagrees");
    }
}

/** @brief 在给定场上轮换求解，原生入口仅依赖公共引导和地图范围。
 * @param arm 实验定义。
 * @param scene 本轮已生成的可选场。
 * @param problem 与前端无关的统一初值。
 * @param map 当前地图。
 * @param body 机体包络与证据时间。
 * @param prefix 当前任务和轮次，空串表示预热。
 */
void execute(const Arm &arm, const Scene &scene, const Problem &problem, const nav::MapView &map,
             const nav::Query &body, const std::string &prefix) {
    if (!arm.isValid() || !scene.isValid()) {
        throw std::logic_error("invalid experiment");
    }
    const bool native = arm.source == Source::Native;
    const bool hull = arm.source == Source::Hull;
    const Field &field = native ? scene.native : scene.imported;
    const bool ready = hull ? scene.bound.has_value() : static_cast<bool>(field);
    const Problem &hard = hull && scene.bound ? *scene.bound : problem;
    Trial trial;
    if (ready) {
        const opt::SolveOptions options;
        const opt::Coordinates coordinates(hard, options.minimum_s, options.scales);
        const Strategy strategy{ProofMode::Reuse, true, arm.metric, arm.trust,
                                arm.stable_exit, arm.evaluations};
        trial = solve(hard, coordinates, hull ? Mode::Hull : Mode::Field, field, strategy);
    }
    if (prefix.empty()) {
        return;
    }

    // 记录成功与失败的真实工作量，前端未生成时不填任何质量值。
    const auto &solution = trial.solution;
    const double imported_ms = hull ? 0 : scene.import_ms;
    const double geometry_ms = native ? scene.native_ms : scene.ciri_ms + imported_ms;
    std::cout << prefix << arm.name << ',' << geometry_ms << ',' << trial.solve_ms << ','
              << trial.verify_ms << ',' << trial.curvature.elapsed_ms << ',' << solution.iterations << ','
              << solution.evaluations << ',' << opt::stopName(solution.stop) << ',' << trial.field_passes << ','
              << trial.curvature.max_rank << ',' << trial.curvature.multi_updates << ',' << trial.curvature.fallback
              << ',' << trial.trust.rejects << ',' << trial.trust.shrinks << ',' << trial.trust.expands << ',';
    if (!ready) {
        std::cout << "no_geometry,,,,,,,,,,\n";
        return;
    }
    if (!hull && trial.isValid()) {
        crossCheck(problem, field, trial);
    }
    writeQuality(std::cout, trial, hard, map, body);
}

/** @brief 同一帧上的全方向任务，标识重复折线，原始请求失败也保留一行。
 * @param frame 录包中的扫描序号。
 * @param map 固定地图。
 * @param origin 世界系传感器位置（米）。
 * @param experiment 独立运行、含 CIRI 的对照或原生等预算消融。
 */
void runFrame(int frame, const nav::MapView &map, const nav::Position &origin, Experiment experiment) {
    const bool compare = experiment == Experiment::Compare;
    const bool measure = experiment != Experiment::Native;
    const Arm *table = compare ? arms.data() : fixed_arms.data();
    const auto count = compare ? arms.size() : fixed_arms.size();
    constexpr int headings = 24;
    constexpr int repetitions = 8;
    constexpr double target_m = 9;
    const nav::Settings settings;
    const auto age_ns = static_cast<std::uint64_t>(settings.evidence_s * nav::ns_per_s);
    const nav::Query body{map.stampNs(), age_ns, settings.half_extent_m};
    std::vector<nav::Path> guides;
    for (int ray = 0; ray < headings; ++ray) {
        // 1. 先确定独立的搜索结果，再建立任何一种几何，保持失败统计完整。
        const double angle = ray * 2 * std::acos(-1.0) / headings;
        const nav::Position direction(std::cos(angle), std::sin(angle), 0);
        const auto start = nav::Clock::now();
        const auto guide = searchGuide(map, body, origin, origin + target_m * direction);
        const double search_ms = Milliseconds(nav::Clock::now() - start).count();
        if (!guide) {
            constexpr int missing_columns_to_status = 22;
            std::cout << frame << ',' << ray << ',' << search_ms << std::string(missing_columns_to_status, ',')
                      << "no_route,,,,,,,,,,\n";
            continue;
        }
        const auto match = std::find(guides.begin(), guides.end(), guide->points_m);
        const auto id = std::distance(guides.begin(), match);
        if (match == guides.end()) {
            guides.push_back(guide->points_m);
        }
        const auto problem = freeProblem(guide->points_m, workspace(map, body));
        std::ostringstream key;
        key << frame << ',' << ray << ',' << search_ms << ',' << id << ',' << guide->fallback << ','
            << guide->final << ',' << problem.corridors.size() << ',' << (guide->points_m.back() - origin).norm() << ',';

        // 2. 独立模式只执行一次原生规划。消融模式包含预热并平衡两种构造器的执行顺序。
        const int last = measure ? repetitions : 1;
        for (int round = measure ? 0 : 1; round <= last; ++round) {
            Scene scene;
            const bool control_first = compare && (round + ray) % 2 == 0;
            if (control_first) {
                addControl(map, body, *guide, scene);
            }
            addNative(map, body, *guide, scene);
            if (compare && !control_first) {
                addControl(map, body, *guide, scene);
            }
            const auto prefix = round == 0 ? std::string{} : key.str() + std::to_string(round) + ",";
            if (!measure) {
                execute(baseline, scene, problem, map, body, prefix);
                continue;
            }
            for (std::size_t slot = 0; slot < count; ++slot) {
                const auto &arm = table[(slot + round + ray) % count];
                execute(arm, scene, problem, map, body, prefix);
            }
        }
    }
}
}
}

/** @brief 原生场独立回放，只有显式指定对照时才构建 CIRI。
 * @param argc 程序名、路径和可选的对照开关。
 * @param argv 调用期借用的非空参数表。
 * @return 完成返回零，输入不符或回归冲突返回非零。
 */
int main(int argc, char **argv) {
    constexpr int scan_index = 1;
    constexpr int option_index = 2;
    auto experiment = forest::Experiment::Native;
    if (argc == option_index + 1 && std::string(argv[option_index]) == "--compare") {
        experiment = forest::Experiment::Compare;
    } else if (argc == option_index + 1 && std::string(argv[option_index]) == "--budget") {
        experiment = forest::Experiment::Fixed;
    } else if (argc != option_index) {
        std::cerr << "usage: forest_native SCANS [--compare|--budget]\n";
        return EXIT_FAILURE;
    }
    try {
        std::cout << std::setprecision(12)
                  << "frame,ray,search_ms,guide,fallback,final,cells,chord_m,round,mode,geometry_ms,"
                     "solve_ms,verify_ms,metric_ms,iterations,evaluations,stop,field_passes,max_rank,"
                     "multi_updates,metric_reject,rejects,shrinks,expands,status,best_step,duration_s,"
                     "length_m,snap,physical,peak_v,peak_a,peak_j,extra_m,constraint_excess_m\n";
        forest::replay(argv[scan_index], [experiment](int frame, const auto &map, const auto &origin) {
            forest::runFrame(frame, map, origin, experiment);
        });
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
