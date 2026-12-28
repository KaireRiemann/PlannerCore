#include "io/replay.hpp"
#include "planning/flight.hpp"
#include "routing/atlas.hpp"
#include "routing/graph.hpp"
#include "runtime/polish.hpp"
#include "runtime/quality.hpp"
#include <algorithm>
#include <array>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace forest {
namespace {
constexpr int branches = 3;
constexpr int main_budget = 600;
constexpr int polish_budget = 120;
constexpr int stages = 2;
constexpr int extended = main_budget + stages * polish_budget;
constexpr int rounds = 4;
constexpr double proof_depth_m = 0;
enum class Arm { Single, Separate, One, Joint, Channels, Long };
constexpr std::array order{Arm::Single, Arm::Separate, Arm::One, Arm::Joint, Arm::Channels, Arm::Long};

struct Inputs {
    const nav::MapView &map;
    nav::Query body;
    const Roadmap &graph;
    Mission mission;

    /** @brief 检查同一帧的证据时间。
     * @return 机体查询与当前冻结地图同步时为真。
     */
    bool isValid() const {
        return body.isValid() && body.until_ns == map.stampNs();
    }
};

struct Work {
    Progress progress;
    Field joint;
    Seeds guides;
    std::size_t cells = 0;
    std::size_t fields = 0;
    std::size_t used_reps = 0;
    std::string relation = "unused";
    double search_ms = 0;
    double geometry_ms = 0;
    double channels_ms = 0;
    double optimize_ms = 0;
    double elapsed_ms = 0;

    /** @brief 检查一组计算量和阶段计时。
     * @return 交付状态有效，计时非负时为真。
     */
    bool isValid() const {
        return progress.isValid() && search_ms >= 0 && geometry_ms >= 0 &&
            channels_ms >= 0 && optimize_ms >= 0 && elapsed_ms >= 0;
    }
};

/** @brief 计算离线串行经过时间。
 * @param start 单调时钟起点。
 * @return 至调用时的毫秒数。
 */
double elapsed(nav::Clock::time_point start) {
    return std::chrono::duration<double, std::milli>(nav::Clock::now() - start).count();
}

/** @brief 以长度排序同端点代表，避免在测量前先做轨迹求解。
 * @param path 世界系折线。
 * @return 累计弦长（米）。
 */
double length(const nav::Path &path) {
    double distance_m = 0;
    for (std::size_t index = 1; index < path.size(); ++index) {
        distance_m += (path[index] - path[index - 1]).norm();
    }
    return distance_m;
}

/** @brief 主引导固定，后续槽优先给短通道代表，剩余再用原始多样化折线。
 * @param input 同帧证据。
 * @param field 联合场。
 * @param paths 原始等端点引导池。
 * @param[in,out] work 通道证据及替换计数。
 * @return 同样大小的候选集合，通道分析失败回退原始集合。
 */
Seeds selectChannels(const Inputs &input, const Field &field, const Seeds &paths, Work &work) {
    auto report = channels(input.map, input.body, field, paths.front(), proof_depth_m);
    if (!report || !report->isValid()) {
        work.relation = "failed";
        return paths;
    }
    work.relation = "undecided";
    if (report->relation == Relation::Distinct) {
        work.relation = "distinct";
    } else if (report->relation == Relation::Equivalent) {
        work.relation = "equivalent";
    }
    auto &candidates = report->paths_m;
    std::stable_sort(candidates.begin(), candidates.end(), [](const auto &left, const auto &right) {
        return length(left) < length(right);
    });

    // 不对已简化的代表宣称同伦类别，两池按折线去重且共享求值上限。
    Seeds selected{paths.front()};
    const auto append = [&](const Seeds &pool) {
        for (const auto &path : pool) {
            if (selected.size() == paths.size()) {
                break;
            }
            if (std::find(selected.begin(), selected.end(), path) == selected.end()) {
                selected.push_back(path);
            }
        }
    };
    append(candidates);
    work.used_reps = selected.size() - 1;
    append(paths);
    return selected;
}

/** @brief 一个冷启动组的全流程，自搜索开始累计到全部候选选优完成。
 * @param input 共享的静态可达图与端点。
 * @param arm 生成和初始化策略。
 * @return 含失败分支工作的已证结果。
 */
Work run(const Inputs &input, Arm arm) {
    Work work;
    const auto start = nav::Clock::now();
    const bool independent = arm == Arm::Single || arm == Arm::Separate;
    const int count = arm == Arm::Single ? 1 : branches;
    auto paths = input.graph.seeds(input.map, input.body, input.mission, count);
    work.search_ms = elapsed(start);

    // 独立场各自裁域和采集，联合场一次采集整个外盒。失败分支不借用其他组几何。
    const auto geometry = nav::Clock::now();
    std::vector<Field> fields;
    if (independent) {
        for (const auto &path : paths) {
            try {
                fields.push_back(generateField(input.map, input.body, path));
            } catch (const std::runtime_error &) {
                fields.emplace_back();
            }
        }
    } else {
        fields.push_back(jointField(input.map, input.body, paths).value_or(Field{}));
    }
    for (const auto &field : fields) {
        work.cells += cellCount(field);
        work.fields += static_cast<bool>(field);
    }
    work.geometry_ms = elapsed(geometry);

    // 固定首条求解可分离多种子扩展覆盖的贡献。通道组显式支付分析开销。
    if (arm == Arm::One) {
        paths.resize(1);
    }
    if (arm == Arm::Channels && fields.front()) {
        const auto topology = nav::Clock::now();
        paths = selectChannels(input, fields.front(), paths, work);
        work.channels_ms = elapsed(topology);
    }

    // 各分支均分总求值上限，禁止将无解分支的开销从统计中扣掉。
    const auto optimization = nav::Clock::now();
    const int budget = arm == Arm::Long ? extended : main_budget;
    const int quota = budget / static_cast<int>(paths.size());
    for (std::size_t seed = 0; seed < paths.size(); ++seed) {
        const auto &field = independent ? fields[seed] : fields.front();
        if (!field) {
            continue;
        }
        const auto hard = freeProblem(paths[seed], workspace(input.map, input.body));
        compete(input.map, input.body, hard, field, {Mode::Field, quota, false, false, seed}, work.progress);
    }
    work.optimize_ms = elapsed(optimization);
    // 保留联合场，允许后续把同一份剩余预算分给替代通道或局部精修。
    if (arm == Arm::Joint) {
        work.joint = fields.front();
        work.guides = std::move(paths);
    }
    work.elapsed_ms = elapsed(start);
    return work;
}

/** @brief 写出一个真实请求，未证任务同样保留时间和预算。
 * @param prefix 固定端点与轮次 CSV 前缀。
 * @param label 方法名称。
 * @param work 已计时的求解结果。
 * @param input 仅用于表外重复扫掠、峰值和弧长诊断。
 */
void emit(const std::string &prefix, const char *label, const Work &work, const Inputs &input) {
    if (!work.isValid()) {
        throw std::logic_error("invalid stage four output");
    }
    if (prefix.empty()) {
        return;
    }
    const auto &log = work.progress;
    std::cout << prefix << label << ',' << work.cells << ',' << work.fields << ',' << work.relation
              << ',' << work.used_reps << ',' << work.search_ms << ',' << work.geometry_ms << ','
              << work.channels_ms << ',' << work.optimize_ms << ',' << work.elapsed_ms << ','
              << log.attempts << ',' << log.feasible << ',' << log.evaluations << ',' << log.improvements
              << ',' << log.margin_rejects << ',';
    if (!log.best) {
        std::cout << ",,unverified,,,,,,,,,,\n";
        return;
    }
    const auto &best = *log.best;
    std::cout << best.seed << ',' << best.hard.corridors.size() << ',';
    writeQuality(std::cout, best.trial, best.hard, input.map, input.body);
}

/** @brief 从同一个已证前缀工作量分叉，不改变主组状态。
 * @param input 冻结任务。
 * @param base 联合场已完成的初始计算，时间逐组加回。
 * @param prefix 任务 CSV 前缀。
 * @param label 分支名称。
 * @param adaptive 是否拆分和合并。
 * @param protect 是否拒绝附加余量下降。
 */
void polish(const Inputs &input, const Work &base, const std::string &prefix, const char *label,
            bool adaptive, bool protect) {
    Work work = base;
    const auto begin = nav::Clock::now();
    refine(input.map, input.body, adaptive ? Edit::Split : Edit::Preserve, polish_budget, protect, work.progress);
    const double first_ms = elapsed(begin);
    if (adaptive && !protect) {
        Work checkpoint = work;
        checkpoint.optimize_ms += first_ms;
        checkpoint.elapsed_ms += first_ms;
        emit(prefix, "split", checkpoint, input);
    }

    const auto second = nav::Clock::now();
    refine(input.map, input.body, adaptive ? Edit::Merge : Edit::Preserve, polish_budget, protect, work.progress);
    const double extra_ms = first_ms + elapsed(second);
    work.optimize_ms += extra_ms;
    work.elapsed_ms += extra_ms;
    emit(prefix, label, work, input);
}

/** @brief 用同等附加预算尝试一条通道代表，保留全部原图搜索候选的交付解。
 * @param input 冻结任务。
 * @param base 已完成多起点求解的联合场。
 * @param prefix 任务 CSV 前缀。
 */
void reserveChannel(const Inputs &input, const Work &base, const std::string &prefix) {
    Work work = base;
    const auto start = nav::Clock::now();
    if (work.joint) {
        const auto selected = selectChannels(input, work.joint, work.guides, work);
        work.channels_ms = elapsed(start);
        const auto begin = nav::Clock::now();
        const auto alternative = std::find_if(selected.begin(), selected.end(), [&](const auto &path) {
            return std::find(work.guides.begin(), work.guides.end(), path) == work.guides.end();
        });
        work.used_reps = static_cast<std::size_t>(alternative != selected.end());
        if (alternative != selected.end()) {
            const auto hard = freeProblem(*alternative, workspace(input.map, input.body));
            const Request request{Mode::Field, extended - main_budget, false, false, work.guides.size()};
            compete(input.map, input.body, hard, work.joint, request, work.progress);
        }
        work.optimize_ms += elapsed(begin);
    }
    work.elapsed_ms += elapsed(start);
    emit(prefix, "reserve", work, input);
}

/** @brief 在固定图上轮换方法，预热结果不入表。
 * @param input 当前任务。
 * @param key 帧、任务、端点与图成本。
 * @param offset 轮换顺序偏移量。
 */
void measure(const Inputs &input, const std::string &key, std::size_t offset) {
    if (!input.isValid()) {
        throw std::logic_error("stale evidence");
    }
    for (int round = 0; round <= rounds; ++round) {
        const auto prefix = round ? key + std::to_string(round) + "," : std::string{};
        for (std::size_t slot = 0; slot < order.size(); ++slot) {
            const auto arm = order[(slot + round + offset) % order.size()];
            const auto work = run(input, arm);
            switch (arm) {
                case Arm::Single:
                    emit(prefix, "single", work, input);
                    break;
                case Arm::Separate:
                    emit(prefix, "separate", work, input);
                    break;
                case Arm::One:
                    emit(prefix, "one", work, input);
                    break;
                case Arm::Channels:
                    emit(prefix, "channels", work, input);
                    break;
                case Arm::Long:
                    emit(prefix, "long", work, input);
                    break;
                case Arm::Joint:
                    emit(prefix, "joint", work, input);
                    reserveChannel(input, work, prefix);
                    polish(input, work, prefix, "fixed", false, false);
                    polish(input, work, prefix, "adaptive", true, false);
                    polish(input, work, prefix, "guarded", true, true);
                    break;
            }
        }
    }
}

/** @brief 建立一次共享图，每个任务读取同一个证据版本。
 * @param frame 录包扫描序号。
 * @param map 冻结全局地图。
 * @param origin 原始传感器世界位置（米）。
 */
void evaluateFrame(int frame, const nav::MapView &map, const nav::Position &origin) {
    const nav::Settings settings;
    const auto age_ns = static_cast<std::uint64_t>(settings.evidence_s * nav::ns_per_s);
    const nav::Query body{map.stampNs(), age_ns, settings.half_extent_m};
    const auto start = nav::Clock::now();
    const Roadmap graph(map, body, origin);
    const double graph_ms = elapsed(start);
    const auto missions = graph.missions();
    for (std::size_t index = 0; index < missions.size(); ++index) {
        const auto mission = missions[index];
        const auto path = graph.seeds(map, body, mission, 1).front();
        std::ostringstream key;
        key << std::setprecision(12) << frame << ',' << index << ',' << graph_ms << ',';
        for (const auto &endpoint : {path.front(), path.back()}) {
            key << endpoint.x() << ',' << endpoint.y() << ',' << endpoint.z() << ',';
        }
        key << (path.back() - path.front()).norm() << ',';
        measure({map, body, graph, mission}, key.str(), index);
        std::cout.flush();
    }
}
}
}

/** @brief 在加宽的离线森林地图上执行长距离任务。
 * @param argc 程序名及点云文件。
 * @param argv 调用期借用的参数表。
 * @return 成功返回零，数据错误或证书不符返回非零。
 */
int main(int argc, char **argv) {
    constexpr int arguments = 2;
    constexpr int scan_index = 1;
    if (argc != arguments) {
        return EXIT_FAILURE;
    }
    try {
        std::cout << std::setprecision(12)
                  << "frame,task,graph_ms,start_x,start_y,start_z,goal_x,goal_y,goal_z,chord_m,round,mode,"
                     "cells,fields,relation,reps,search_ms,geometry_ms,channels_ms,optimize_ms,elapsed_ms,"
                     "attempts,feasible,evaluations,improvements,margin_rejects,seed,pieces,status,best_step,"
                     "duration_s,length_m,snap,physical,peak_v,peak_a,peak_j,extra_m,workspace_excess_m\n";
        forest::replay(argv[scan_index], forest::evaluateFrame, false, forest::Window::Global);
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
