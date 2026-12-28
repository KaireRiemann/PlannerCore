#include "runtime/ablation.hpp"
#include "runtime/quality.hpp"
#include "certification/schedule.hpp"
#include <iostream>

namespace forest {
namespace {
using Milliseconds = std::chrono::duration<double, std::milli>;
enum class Geometry { Bound, Imported, Neutral, Native };

struct Arm {
    const char *name;
    Geometry geometry;
    Strategy strategy;

    /** @brief 检查实验名与正交模式。
     * @return 有标识且配置合法时为真。
     */
    bool isValid() const {
        return name && *name && strategy.isValid();
    }
};
constexpr Strategy delayed{ProofMode::Reuse, true};
constexpr std::array arms{
    Arm{"hull", Geometry::Bound, {}},
    Arm{"hull_late", Geometry::Bound, {ProofMode::Reference, true}},
    Arm{"hull_coupled", Geometry::Bound, {ProofMode::Reference, true, Metric::Coupled}},
    Arm{"field", Geometry::Imported, {}},
    Arm{"late_only", Geometry::Imported, {ProofMode::Reference, true}},
    Arm{"hierarchy", Geometry::Imported, {ProofMode::Hierarchy, false}},
    Arm{"reuse", Geometry::Imported, {ProofMode::Reuse, false}},
    Arm{"delay", Geometry::Imported, {ProofMode::Hierarchy, true}},
    Arm{"combined", Geometry::Imported, delayed},
    Arm{"coupled", Geometry::Imported, {ProofMode::Reuse, true, Metric::Coupled}},
    Arm{"outer", Geometry::Imported, {ProofMode::Reuse, true, Metric::Outer}},
    Arm{"analytic", Geometry::Imported, {ProofMode::Reuse, true, Metric::Analytic}},
    Arm{"neutral", Geometry::Neutral, delayed},
    Arm{"neutral_coupled", Geometry::Neutral, {ProofMode::Reuse, true, Metric::Coupled}},
    Arm{"neutral_analytic", Geometry::Neutral, {ProofMode::Reuse, true, Metric::Analytic}},
    Arm{"native", Geometry::Native, delayed},
    Arm{"native_coupled", Geometry::Native, {ProofMode::Reuse, true, Metric::Coupled}},
    Arm{"native_analytic", Geometry::Native, {ProofMode::Reuse, true, Metric::Analytic}}
};

struct Construction {
    Field field;
    double ciri_ms = 0;
    double field_ms = 0;

    /** @brief 检查几何构造能否交给场求解。
     * @return 字段齐全且存在已审计的场时为真。
     */
    bool isValid() const {
        return field && ciri_ms >= 0 && field_ms >= 0;
    }
};

/** @brief 在统一折线上独立计时原始凸域膨胀、场导入与原生生成，排除共同搜索。
 * @param map 冻结地图。
 * @param body 米制包络及证据时间。
 * @param guide_m 统一输入折线（米）。
 * @param native 为真时不调用 CIRI。
 * @return 本轮的只读场及分项时间，生成失败时场为空。
 */
Construction construct(const nav::MapView &map, const nav::Query &body,
                       const nav::Path &guide_m, bool native) {
    Construction result;
    nav::Route rebuilt;
    if (!native) {
        rebuilt.guide_m = guide_m;
        const auto start = nav::Clock::now();
        const nav::SearchOptions search;
        for (std::size_t row = 1; row < guide_m.size(); ++row) {
            auto region = map.inflatePolytope(guide_m[row - 1], guide_m[row], search.expansion_m,
                                              body, search.ciri_iterations);
            if (!region) {
                throw std::runtime_error("inconsistent CIRI rebuild");
            }
            rebuilt.regions.push_back(std::move(*region));
        }
        result.ciri_ms = Milliseconds(nav::Clock::now() - start).count();
    }

    // 两侧都计入风险体素枚举、索引构造和场审计，几何失败显式记录。
    const auto begin = nav::Clock::now();
    try {
        result.field = native ? generateField(map, body, guide_m) : buildField(map, body, rebuilt);
    } catch (const std::runtime_error &error) {
        std::cerr << error.what() << '\n';
    }
    result.field_ms = Milliseconds(nav::Clock::now() - begin).count();
    return result;
}

/** @brief 在独立工作区强制按第一阶段参考算法复核每个最终场解。
 * @param problem 解绑问题与静止边界。
 * @param field 同一场快照。
 * @param trial 候选所有权由调用方保留。
 * @return 参考复核通过时为真，无候选时跳过。
 */
bool auditWinner(const Problem &problem, const Field &field, const Trial &trial) {
    if (!trial.isValid()) {
        return true;
    }
    Trial audit;
    Schedule reference(problem, field, {}, 0, audit);
    const auto &best = *trial.solution.best;
    const auto &state = best.physical;
    Problem::Curve curve;
    curve.generate(state.points_m, problem.head, problem.tail, state.durations_s);
    reference.accept({}, state, best.terms, curve);
    return audit.field_passes == 1;
}

/** @brief 写出原始阶段计时、证书和二阶更新工作量，保留失败组。
 * @param trial 求解记录，未运行时为空记录。
 * @param ready 可用的试验输入。
 */
void writeStats(const Trial &trial, bool ready) {
    const auto &record = trial.solution;
    const auto &proof = trial.proof;
    const auto &metric = trial.curvature;
    std::cout << trial.solve_ms << ',' << trial.verify_ms << ',' << record.iterations << ','
              << record.evaluations << ',' << record.checks << ',' << trial.field_checks << ','
              << trial.field_passes << ',' << opt::stopName(record.stop) << ','
              << proof.sampled_rejections << ',' << proof.convex << ',' << proof.recursive << ','
              << proof.reused << ',' << proof.leaves << ',' << proof.violations << ',' << proof.unresolved
              << ',' << proof.deferred << ',' << proof.replayed << ',' << metric.elapsed_ms << ','
              << metric.active << ',' << metric.updates << ',' << metric.fallback << ','
              << record.metric.builds << ',' << record.metric.fallbacks << ',';
    if (!ready) {
        std::cout << "no_field,,,,,,,,,,\n";
    }
}
}

void ablate(const nav::MapView &map, const nav::Query &body, const nav::Route &route,
            const std::string &prefix, int offset) {
    // 1. 等段数消融沿用原始预条件。生成器对照只用全窗尺度，杜绝隐式 CIRI 依赖。
    const auto inset = nav::Position::Constant(body.half_extent_m);
    const auto bounds = map.bounds();
    const nav::Box workspace{bounds.lower_m + inset, bounds.upper_m - inset};
    const auto bound = prepare(route, workspace, Mode::Hull);
    const auto problem = freeProblem(route.guide_m, workspace);
    const opt::SolveOptions options;
    const opt::Coordinates shared(bound, options.minimum_s, options.scales);
    const opt::Coordinates neutral(problem, options.minimum_s, options.scales);

    // 2. 独立重建两套场，轮换先后顺序，首轮预热不入表。
    constexpr int repetitions = 8;
    for (int round = 0; round <= repetitions; ++round) {
        const bool native_first = (round + offset) % 2 == 0;
        const auto first = construct(map, body, route.guide_m, native_first);
        const auto second = construct(map, body, route.guide_m, !native_first);
        const auto &imported = native_first ? second : first;
        const auto &native = native_first ? first : second;
        for (std::size_t slot = 0; slot < arms.size(); ++slot) {
            const auto &arm = arms[(slot + round + offset) % arms.size()];
            const bool binding = arm.geometry == Geometry::Bound;
            const bool independent = arm.geometry == Geometry::Neutral || arm.geometry == Geometry::Native;
            const auto &build = arm.geometry == Geometry::Native ? native : imported;
            const bool ready = binding || build.isValid();
            Trial trial;
            if (!arm.isValid()) {
                throw std::logic_error("invalid ablation arm");
            }
            if (ready) {
                trial = solve(binding ? bound : problem, independent ? neutral : shared,
                              binding ? Mode::Hull : Mode::Field, build.field, arm.strategy);
            }
            if (round == 0) {
                continue;
            }

            // 3. 表外复核保证加速策略的交付语义与参考算法一致，再独立扫掠原地图。
            if (!binding && !auditWinner(problem, build.field, trial)) {
                throw std::runtime_error("reference proof disagrees with accelerated winner");
            }
            std::cout << prefix << round << ',' << arm.name << ',' << build.ciri_ms << ','
                      << (binding ? 0 : build.field_ms) << ',' << (binding ? route.regions.size() : cellCount(build.field))
                      << ',';
            writeStats(trial, ready);
            if (ready) {
                writeQuality(std::cout, trial, bound, map, body);
            }
        }
    }
}
}
