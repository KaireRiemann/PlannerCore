#include "refinement/selection.hpp"
#include "routing/atlas.hpp"
#include "routing/graph.hpp"
#include "runtime/fifth/common.hpp"
#include "runtime/polish.hpp"
#include "runtime/quality.hpp"
#include <iomanip>
#include <iostream>
#include <sstream>

namespace forest::fifth {
namespace {
enum class Source { Nominal, Padded, Turning };

struct Pool {
    std::vector<Certified> certified;
    std::vector<Quality> quality;
    int evaluations = 0;
    double search_ms = 0;
    double field_ms = 0;
    double solve_ms = 0;
    bool connected = false;
    bool generated = false;
    bool changed = false;

    /** @brief 校验时间和同下标记录。
     * @return 每个质量项都有对应已证曲线且工作量合法。
     */
    bool isValid() const {
        return certified.size() == quality.size() && evaluations >= 0 &&
            search_ms >= 0 && field_ms >= 0 && solve_ms >= 0 && (!generated || connected);
    }
};

/** @brief 固定公共搜索池的前两个槽位，只在第三槽尝试有向边动力学路径。
 * @param map 当前冻结大窗。
 * @param body 当前规划包络。
 * @param roadmap 与包络匹配的图。
 * @param mission 固定世界端点的任务。
 * @param source 实验组。
 * @param[out] changed 动力学引导是否替换原路径。
 * @return 相同上限的候选折线。
 */
Seeds pathsFor(const nav::MapView &map, const nav::Query &body, const Roadmap &roadmap,
               Mission mission, Source source, bool &changed) {
    auto paths = roadmap.seeds(map, body, mission, branches);
    changed = false;
    if (source != Source::Turning) {
        return paths;
    }
    const nav::Settings settings;
    const auto raw = roadmap.turningPath(mission, settings.cruise_m_s, settings.max_acceleration_m_s2,
                                          settings.max_jerk_m_s3);
    auto route = simplify(map, body, raw);
    if (!route.empty() && std::find(paths.begin(), paths.end(), route) == paths.end()) {
        if (paths.size() == branches) {
            paths.pop_back();
        }
        paths.push_back(std::move(route));
        changed = true;
    }
    return paths;
}

/** @brief 对每条已证轨迹按原机体与附加硬包络分别进行独立地图复核。
 * @param map 当前地图。
 * @param candidate 求解完成的静止端点轨迹。
 * @param source 原尺寸或预留机体。
 * @return 以米为单位、相对原机体的余量下界及精确阈值判定。
 */
Quality inspect(const nav::MapView &map, const Certified &candidate, Source source) {
    const auto &state = candidate.trial.solution.best->physical;
    Problem::Curve curve;
    curve.generate(state.points_m, candidate.hard.head, candidate.hard.tail, state.durations_s);
    const auto original = sweptMargin(map, envelope(map, 0), curve);
    const auto padded = sweptMargin(map, envelope(map, reserve_m), curve);
    if (!original || (source != Source::Nominal && !padded)) {
        throw std::logic_error("envelope regression");
    }

    // 直接测试恰好 20 mm 的闭包络，避免二分格点舍入造成阈值误判。
    const auto &terms = candidate.trial.solution.best->terms;
    const double energy = terms.energy / candidate.hard.policy.weights.energy;
    const double lower_m = padded ? std::max(*original, reserve_m) : *original;
    return {candidate.cost(), energy, lower_m, padded.has_value()};
}

/** @brief 从相同目标搜索到每路认证，记录真实失败开销。
 * @param map 当前大窗。
 * @param graph 对应机体规格的图。
 * @param primary 基准任务，仅使用首尾世界坐标。
 * @param source 生成策略。
 * @return 已证池或带各层状态的空池。
 */
Pool plan(const nav::MapView &map, const Roadmap &graph, const nav::Path &primary, Source source) {
    Pool pool;
    const auto body = envelope(map, source == Source::Nominal ? 0 : reserve_m);
    const auto start = nav::Clock::now();
    const auto task = graph.locate(primary.front(), primary.back());
    if (!task) {
        pool.search_ms = elapsed(start);
        return pool;
    }
    pool.connected = true;
    const auto paths = pathsFor(map, body, graph, *task, source, pool.changed);
    pool.search_ms = elapsed(start);

    const auto begin = nav::Clock::now();
    const auto field = jointField(map, body, paths);
    pool.field_ms = elapsed(begin);
    if (!field) {
        return pool;
    }
    pool.generated = true;

    // 不回收失败分支的求值预算，所有选优策略竞争同一批候选。
    const auto solve_start = nav::Clock::now();
    for (std::size_t index = 0; index < paths.size(); ++index) {
        const auto hard = freeProblem(paths[index], workspace(map, body));
        Progress result;
        compete(map, body, hard, *field, {Mode::Field, per_branch, false, false, index}, result);
        pool.evaluations += result.evaluations;
        if (result.best) {
            pool.quality.push_back(inspect(map, *result.best, source));
            pool.certified.push_back(std::move(*result.best));
        }
    }
    pool.solve_ms = elapsed(solve_start);
    return pool;
}

/** @brief 按显式策略输出候选，失败保留分母和计时。
 * @param map 当前地图，质量表始终以原始机体作为余量零点。
 * @param key 任务与轮次标识。
 * @param name 方法名。
 * @param pool 共享已证池。
 * @param policy 候选选优规则。
 */
void emit(const nav::MapView &map, const std::string &key, const char *name, const Pool &pool, Selection policy) {
    if (!pool.isValid()) {
        throw std::logic_error("invalid planning pool");
    }
    const auto start = nav::Clock::now();
    const auto index = choose(pool.quality, policy);
    const double elapsed_ms = pool.search_ms + pool.field_ms + pool.solve_ms + elapsed(start);
    std::cout << key << name << ',' << pool.connected << ',' << pool.generated << ',' << pool.changed
              << ',' << pool.quality.size() << ',' << pool.evaluations << ',' << pool.search_ms << ','
              << pool.field_ms << ',' << pool.solve_ms << ',' << elapsed_ms << ',';
    if (!index) {
        std::cout << ",,,unverified,,,,,,,,,,\n";
        return;
    }
    const auto &best = pool.certified[*index];
    const auto &quality = pool.quality[*index];
    std::cout << best.seed << ',' << quality.meets_reserve << ',' << quality.clearance_m << ',';
    writeQuality(std::cout, best.trial, best.hard, map, envelope(map, 0));
}

/** @brief 同一批第四阶段端点轮换三种冷启动建场方案。
 * @param frame 扫描序号。
 * @param map 当前帧。
 * @param origin 世界传感器原点（米）。
 */
void measure(int frame, const nav::MapView &map, const nav::Position &origin) {
    const auto body = envelope(map, 0);
    const Roadmap nominal(map, body, origin);
    const Roadmap padded(map, envelope(map, reserve_m), origin);
    const auto tasks = nominal.missions();
    constexpr std::array order{Source::Nominal, Source::Padded, Source::Turning};
    const Selection cost{true, false, reserve_m};
    const Selection balanced{true, true, reserve_m};
    for (std::size_t task = 0; task < tasks.size(); ++task) {
        const auto primary = nominal.seeds(map, body, tasks[task], 1).front();
        std::ostringstream prefix;
        prefix << frame << ',' << task << ',' << std::setprecision(12)
               << (primary.back() - primary.front()).norm() << ',';
        for (int round = 1; round <= repeats; ++round) {
            const auto key = prefix.str() + std::to_string(round) + ",";
            for (std::size_t slot = 0; slot < order.size(); ++slot) {
                const auto source = order[(task + round + slot) % order.size()];
                const auto &graph = source == Source::Nominal ? nominal : padded;
                const auto pool = plan(map, graph, primary, source);
                if (source == Source::Nominal) {
                    emit(map, key, "nominal", pool, {false, false, reserve_m});
                    emit(map, key, "post", pool, cost);
                } else if (source == Source::Padded) {
                    emit(map, key, "padded", pool, cost);
                    emit(map, key, "balanced", pool, balanced);
                } else {
                    emit(map, key, "turn", pool, cost);
                    emit(map, key, "combined", pool, balanced);
                }
            }
        }
        std::cout.flush();
    }
}
}
}

/** @brief 离线硬包络和动力学选路消融。
 * @param argc 程序及扫描文件。
 * @param argv 调用期借用的非空参数表。
 * @return 成功返回零，输入或复核失败返回非零。
 */
int main(int argc, char **argv) {
    constexpr int file_index = 1;
    if (argc != file_index + 1) {
        return EXIT_FAILURE;
    }
    try {
        std::cout << std::setprecision(12)
                  << "frame,task,chord_m,round,mode,connected,generated,changed,candidates,evaluations,"
                     "search_ms,field_ms,solve_ms,elapsed_ms,seed,meets,clearance_m,status,best_step,"
                     "duration_s,length_m,snap,physical,peak_v,peak_a,peak_j,extra_m,outside_m\n";
        forest::replay(argv[file_index], forest::fifth::measure, false, forest::Window::Global);
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
