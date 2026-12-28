#include "refinement/handoff.hpp"
#include "routing/graph.hpp"
#include "runtime/fifth/common.hpp"
#include "runtime/polish.hpp"
#include "runtime/quality.hpp"
#include "streaming/session.hpp"
#include <iomanip>
#include <iostream>
#include <map>
#include <sstream>

namespace forest::fifth {
namespace {
constexpr int horizon_frames = 10;
constexpr int rolling_budget = 100;
enum class Replay { Fixed, Repair, Frozen };
enum class Arm { Cold, Points, Warm, Carry, Rebuild };
constexpr std::array arms{Arm::Cold, Arm::Points, Arm::Warm, Arm::Carry, Arm::Rebuild};

struct Chain {
    FieldSession fields;
    std::optional<Certified> active;
    std::uint64_t stamp_ns = 0;
    std::size_t seeds = 0;
    bool started = false;

    /** @brief 核验反馈状态。
     * @return 在活动轨有锚点且已获证时为真，未启动和中止允许空轨。
     */
    bool isValid() const {
        return !active || (started && seeds > 0 && active->isValid());
    }
};

struct Attempt {
    Progress progress;
    double elapsed_ms = 0;
    opt::Scales errors{};

    /** @brief 检查逐阶接管残差；单位按物理导数阶次为米除以秒的相应幂。
     * @return 无候选或所有阶均满足数值容差时为真。
     */
    bool isValid() const {
        constexpr double tolerance = 1e-5;
        return progress.isValid() && elapsed_ms >= 0 &&
            std::all_of(errors.begin(), errors.end(), [](double error) { return error <= tolerance; });
    }
};

/** @brief 从原任务端点重新生成带余量的锚点轨迹，失败仍保留任务行。
 * @param map 锚帧地图。
 * @param origin 激光雷达世界坐标（米）。
 * @param[in,out] chains 单轮任务，清除前一帧组后原位构造会话。
 */
void initialize(const nav::MapView &map, const nav::Position &origin, std::map<std::size_t, Chain> &chains) {
    chains.clear();
    const auto base = envelope(map, 0);
    const auto body = envelope(map, reserve_m);
    const Roadmap nominal(map, base, origin);
    const Roadmap graph(map, body, origin);
    const auto tasks = nominal.missions();
    for (std::size_t task = 0; task < tasks.size(); ++task) {
        auto &chain = chains[task];
        chain.stamp_ns = map.stampNs();
        const auto primary = nominal.seeds(map, base, tasks[task], 1).front();
        const auto mission = graph.locate(primary.front(), primary.back());
        if (!mission) {
            continue;
        }

        // 只在锚帧选通道。即使初次求解无解，后续仍独立测量场维护。
        const auto paths = graph.seeds(map, body, *mission, branches);
        chain.seeds = paths.size();
        const auto field = chain.fields.initialize(map, body, paths);
        if (!field) {
            continue;
        }
        Progress progress;
        for (std::size_t seed = 0; seed < paths.size(); ++seed) {
            const auto hard = freeProblem(paths[seed], workspace(map, body));
            compete(map, body, hard, field, {Mode::Field, per_branch, false, false, seed}, progress);
        }
        chain.active = std::move(progress.best);
        chain.started = chain.active.has_value();
    }
}

/** @brief 在同一切片上求解一组，独立重证全部物理约束。
 * @param map 当前冻结地图。
 * @param snapshots 当帧独立场快照。
 * @param next 当前公共接管条件。
 * @param arm 初值和场来源。
 * @return 已证结果或保留计算量的失败记录，接缝不满足时中止实验。
 */
Attempt evaluate(const nav::MapView &map, const Snapshots &snapshots, const Handoff &next, Arm arm) {
    Attempt result;
    const auto &field = arm == Arm::Rebuild ? snapshots.rebuilt : snapshots.updated;
    if (!field) {
        return result;
    }

    // 初值唯一差异为物理变量来源。单次求值仅检查平移后的余轨。
    const auto begin = nav::Clock::now();
    std::optional<opt::Variables> initial;
    if (arm != Arm::Cold) {
        initial = next.continuation;
    }
    if (arm == Arm::Points) {
        initial->durations_s = next.problem.guide.durations_s;
    }
    const int budget = arm == Arm::Carry ? 1 : rolling_budget;
    const Request request{Mode::Field, budget, false, false, 0};
    compete(map, envelope(map, reserve_m), next.problem, field, request, result.progress, initial);
    if (const auto &best = result.progress.best) {
        result.errors = seamError(next.problem, best->trial.solution.best->physical);
    }
    result.elapsed_ms = elapsed(begin);
    if (!result.isValid() || result.progress.evaluations > budget) {
        throw std::runtime_error("invalid handoff or evaluation budget");
    }
    return result;
}

/** @brief 输出单组当帧记录。失败不填充余量与轨迹指标。
 * @param map 当前地图，余量以原始机体为零点。
 * @param prefix 当帧各组共享的 CSV 前缀。
 * @param arm 组别。
 * @param chosen 是否驱动下一接管时刻。
 * @param result 该组结果及计算量。
 */
void emit(const nav::MapView &map, const std::string &prefix, Arm arm, bool chosen, const Attempt &result) {
    static const std::map<Arm, std::string> labels{{Arm::Warm, "warm"}, {Arm::Carry, "carry"},
        {Arm::Cold, "cold"}, {Arm::Points, "points"}, {Arm::Rebuild, "rebuild"}};
    std::cout << prefix << labels.at(arm) << ',' << chosen << ',' << result.progress.evaluations << ','
              << result.elapsed_ms << ',';
    if (!result.progress.best) {
        std::cout << ",,,,,unverified,,,,,,,,,,\n";
        return;
    }
    for (const auto error : result.errors) {
        std::cout << error << ',';
    }
    const auto &best = *result.progress.best;
    std::cout << reserve_m + best.margin_m << ',';
    writeQuality(std::cout, best.trial, best.hard, map, envelope(map, 0));
}

struct Frame {
    Replay mode = Replay::Fixed;
    std::uint64_t stamp_ns = 0;
    const Roadmap *graph = nullptr;
    double graph_ms = 0;

    /** @brief 校验本帧策略依赖。
     * @return 仅修复策略持有调用期的只读路线图，时钟和计时均有效。
     */
    bool isValid() const {
        return (mode == Replay::Repair) == bool(graph) && stamp_ns > 0 && graph_ms >= 0;
    }
};

/** @brief 串行推进一条共同反馈轨迹，按轮次轮换各组顺序。
 * @param map 当帧大窗，冻结对照始终借用锚点证据。
 * @param[in,out] chain 更新会话并只保留本帧获证的下一条轨迹。
 * @param prefix 已含轮次、任务、锚帧和当前帧的前缀。
 * @param offset 执行顺序偏移。
 * @param frame 执行时钟与可选共享图，只在本次调用有效。
 */
void advance(const nav::MapView &map, Chain &chain, const std::string &prefix,
             std::size_t offset, const Frame &frame) {
    if (!frame.isValid() || !chain.isValid() || frame.stamp_ns <= chain.stamp_ns) {
        throw std::runtime_error("invalid chain clock");
    }
    const auto body = envelope(map, reserve_m);
    Snapshots snapshots;
    if (frame.mode != Replay::Frozen) {
        snapshots = chain.fields.refresh(map, body, offset % 2 == 0);
    } else if (chain.active) {
        snapshots.updated = chain.active->field;
        snapshots.stats.in_window = true;
        snapshots.stats.warm_ready = true;
    }
    const auto &stats = snapshots.stats;
    const double dt_s = double(frame.stamp_ns - chain.stamp_ns) / nav::ns_per_s;
    chain.stamp_ns = frame.stamp_ns;

    // 交接瞬间取旧轨导数。切片和读表是共享成本，求解计时单列。
    const auto begin = nav::Clock::now();
    std::optional<Handoff> next;
    if (chain.active) {
        next = cut(chain.active->hard, chain.active->trial.solution.best->physical, dt_s);
    }
    const auto cut_ms = elapsed(begin);
    const auto old_count = chain.seeds;
    bool attempted = false;
    double repair_ms = 0;
    if (next && frame.graph && !snapshots.updated) {
        // 缺场时以真实接管点重新挂接，替换失败会话。优化变量仍沿用公共切片。
        attempted = true;
        const auto start = nav::Clock::now();
        const auto paths = frame.graph->reconnect(map, body, next->problem.head.col(opt::Position),
                                                   next->problem.tail.col(opt::Position), branches);
        chain.seeds = paths.size();
        chain.fields = FieldSession{};
        snapshots.updated = chain.fields.initialize(map, body, paths);
        repair_ms = elapsed(start);
    }

    // 固定种子组保留重建对照，修复和冻结组只比较同场的四个初值。
    std::ostringstream row;
    row << std::setprecision(12) << prefix << old_count << ',' << chain.started << ',' << bool(chain.active)
        << ',' << dt_s << ',' << stats.in_window << ',' << stats.added << ',' << stats.removed << ','
        << stats.invalidated << ',' << stats.clipped << ',' << stats.blocked << ',' << stats.restarted
        << ',' << stats.cold_ready << ',' << stats.warm_ready << ',' << stats.capture_ms << ','
        << stats.cold_ms << ',' << stats.update_ms << ',' << cut_ms << ',';
    if (next) {
        row << next->merged_short_piece << ',' << next->retimed << ',';
        for (int rank = opt::Velocity; rank < opt::RankCount; ++rank) {
            row << next->problem.head.col(rank).norm() << ',';
        }
    } else {
        row << ",,,,,";
    }

    if (frame.mode != Replay::Fixed) {
        row << frame.graph_ms << ',' << attempted << ',' << chain.seeds << ','
            << bool(snapshots.updated) << ',' << repair_ms << ',';
    }

    // 对照共享同一个起点，固定优先热启动，再试冷启动与完整重建。全失败即中止。
    std::map<Arm, Attempt> results;
    for (std::size_t slot = 0; slot < arms.size(); ++slot) {
        const auto arm = arms[(slot + offset) % arms.size()];
        if (arm == Arm::Rebuild && frame.mode != Replay::Fixed) {
            continue;
        }
        results[arm] = next ? evaluate(map, snapshots, *next, arm) : Attempt{};
    }
    chain.active.reset();
    std::optional<Arm> chosen;
    for (const auto arm : {Arm::Warm, Arm::Cold, Arm::Rebuild}) {
        if (results.count(arm) && results.at(arm).progress.best) {
            chosen = arm;
            break;
        }
    }
    for (const auto &[arm, result] : results) {
        emit(map, row.str(), arm, chosen == arm, result);
    }
    if (chosen) {
        chain.active = std::move(results.at(*chosen).progress.best);
    }
}

/** @brief 以连续地图或冻结锚点回放两个独立帧组。
 * @param file 森林扫描文件。
 * @param round 从一开始的轮次。
 * @param mode 固定种子、重搜修复或静态证据。
 */
void run(const std::string &file, int round, Replay mode) {
    std::map<std::size_t, Chain> chains;
    EdgeCache cache;
    int anchor = first_frame;
    replay(file, [&](int frame, const auto &map, const auto &origin) {
        const bool initial = frame == first_frame || frame == second_frame;
        if (initial) {
            anchor = frame;
            initialize(map, origin, chains);
        }
        if (frame < anchor || frame > anchor + horizon_frames || (mode == Replay::Frozen && !initial)) {
            return;
        }

        // 修复组每帧共享一张增量图，首帧只预热；冻结组每步推进一个录包周期。
        std::optional<Roadmap> graph;
        Frame context{mode, map.stampNs()};
        if (mode == Replay::Repair) {
            const auto begin = nav::Clock::now();
            graph.emplace(map, envelope(map, reserve_m), origin, &cache);
            context.graph = &*graph;
            context.graph_ms = elapsed(begin);
        }
        if (initial && mode != Replay::Frozen) {
            return;
        }

        constexpr int scan_hz = 10;
        const int steps = initial ? horizon_frames : 1;
        for (int step = 1; step <= steps; ++step) {
            const int current = initial ? anchor + step : frame;
            if (initial) {
                context.stamp_ns += nav::ns_per_s / scan_hz;
            }
            for (auto &[task, chain] : chains) {
                std::ostringstream prefix;
                prefix << round << ',' << anchor << ',' << current << ',' << task << ',';
                advance(map, chain, prefix.str(), task + current + round, context);
            }
            std::cout.flush();
        }
    }, true, Window::Global);
}
}
}

/** @brief 运行非零边界滚动接管消融。
 * @param argc 程序、输入文件和回放策略。
 * @param argv 仅调用期借用的非空参数表。
 * @return 成功返回零，输入、求解或审计异常返回非零。
 */
int main(int argc, char **argv) {
    constexpr int file_index = 1;
    constexpr int mode_index = file_index + 1;
    if (argc != mode_index + 1) {
        return EXIT_FAILURE;
    }
    try {
        using forest::fifth::Replay;
        const std::map<std::string, Replay> modes{{"rolling", Replay::Fixed}, {"repair", Replay::Repair},
                                                  {"frozen", Replay::Frozen}};
        const auto mode = modes.at(argv[mode_index]);
        std::cout << std::setprecision(12)
                  << "round,anchor,frame,task,seeds,started,live,dt_s,in_window,added,removed,invalidated,"
                     "clipped,blocked,restarted,cold_ready,warm_ready,capture_ms,cold_ms,update_ms,cut_ms,"
                     "merged,retimed,v0,a0,j0,";
        if (mode != Replay::Fixed) {
            std::cout << "graph_ms,attempted,new_seeds,ready,repair_ms,";
        }
        std::cout << "mode,chosen,evaluations,elapsed_ms,err_p,err_v,err_a,err_j,"
                     "clearance_m,status,best_step,duration_s,length_m,snap,physical,peak_v,peak_a,peak_j,"
                     "extra_m,outside_m\n";
        for (int round = 1; round <= forest::fifth::repeats; ++round) {
            forest::fifth::run(argv[file_index], round, mode);
        }
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
