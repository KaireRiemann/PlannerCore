#include "io/replay.hpp"
#include "planning/flight.hpp"
#include "runtime/ciri.hpp"
#include "runtime/polish.hpp"
#include "runtime/quality.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace forest {
namespace {
constexpr int extra_budget = 120;
constexpr int repeats = 4;
using Milliseconds = std::chrono::duration<double, std::milli>;

/** @brief 在不改变段数与时间初值时，把每个内点移至原出边中点。
 * @param problem 全工作区解绑问题，米制世界坐标。
 * @return 不使用旧交叠几何的平移初值，原首尾位置不变。
 */
Problem shift(const Problem &problem) {
    auto result = problem;
    for (opt::Index row = 0; row < problem.guide.points_m.rows(); ++row) {
        const opt::Vector next = opt::guideKnot(problem, row + 2);
        result.guide.points_m.row(row) = (problem.guide.points_m.row(row) + next.transpose()) / 2;
    }
    return result;
}

/** @brief 逐面保存交叠的单位法向及有向偏差，供外部最大内切球 LP 复核。
 * @param[out] stream 独立的 CSV 记录，调用期间有效。
 * @param key 当前帧与方向。
 * @param bound 固定的逐段 CIRI 问题。
 * @param moved 出边中点初值，仅作诊断。
 */
void exportPlanes(std::ostream &stream, const std::string &key, const Problem &bound, const Problem &moved) {
    for (opt::Index row = 0; row < bound.guide.points_m.rows(); ++row) {
        const opt::Vector initial = bound.guide.points_m.row(row).transpose();
        const opt::Vector shifted = moved.guide.points_m.row(row).transpose();
        for (auto cell : {row, row + 1}) {
            for (const auto &plane : bound.corridors.at(cell)) {
                stream << key << row << ',' << plane.normal.x() << ',' << plane.normal.y() << ','
                       << plane.normal.z() << ',' << plane.offset_m << ','
                       << plane.normal.dot(initial) + plane.offset_m << ','
                       << plane.normal.dot(shifted) + plane.offset_m << '\n';
            }
        }
    }
}

/** @brief 同段数时检验实际最优内点是否逃离原交叠，正值为越界的半空间见证（米）。
 * @param bound 原绑定约束。
 * @param state 最终时空变量。
 * @return 最大面超限下界，网格变化时没有一一对应关系，返回空。
 */
std::optional<double> knotExcess(const Problem &bound, const opt::Variables &state) {
    if (bound.guide.points_m.rows() != state.points_m.rows()) {
        return std::nullopt;
    }
    double excess_m = 0;
    for (opt::Index row = 0; row < state.points_m.rows(); ++row) {
        const opt::Vector knot = state.points_m.row(row).transpose();
        for (auto cell : {row, row + 1}) {
            for (const auto &plane : bound.corridors.at(cell)) {
                excess_m = std::max(excess_m, plane.normal.dot(knot) + plane.offset_m);
            }
        }
    }
    return excess_m;
}

struct LocalCase {
    const nav::MapView &map;
    nav::Query query;
    Scene geometry;
    Problem workspace_problem;
    Problem shifted;

    /** @brief 首先要求相同几何可供所有对照，缺少任一则中止完整回归。
     * @return 冻结帧与三种对照输入均合法时为真。
     */
    bool isValid() const {
        return query.until_ns == map.stampNs() && geometry.bound && geometry.native &&
            geometry.imported && workspace_problem.isValid() && shifted.isValid();
    }
};

/** @brief 回放本地唯一任务，以原始 CIRI 平面作为统一越界诊断。
 * @param scene 冻结任务。
 * @param prefix 帧、方向、轮次，预热为空。
 * @param label 方法名。
 * @param progress 本方法累计已证结果和尝试次数。
 * @param elapsed_ms 求解、复证及地图扫掠毫秒数，不含建场。
 */
void writeLocal(const LocalCase &scene, const std::string &prefix, const char *label,
                const Progress &progress, double elapsed_ms) {
    if (prefix.empty()) {
        return;
    }
    std::cout << prefix << label << ',' << elapsed_ms << ',' << progress.evaluations << ','
              << progress.improvements << ',' << progress.margin_rejects << ',';
    if (!progress.best) {
        std::cout << ",,unverified,,,,,,,,,,\n";
        return;
    }
    const auto &bound = *scene.geometry.bound;
    const auto &delivered = *progress.best;
    const auto &state = delivered.trial.solution.best->physical;
    std::cout << state.durations_s.size() << ',';
    if (const auto excess = knotExcess(bound, state)) {
        std::cout << *excess;
    }
    std::cout << ',';
    writeQuality(std::cout, delivered.trial, bound, scene.map, scene.query);
}

/** @brief 冷启动组轮换执行，三种精修方案从同一原生已证解出发。
 * @param scene 当前任务。
 * @param prefix 帧、方向和轮次。
 * @param round 当前轮次，零预热。
 */
void repeat(const LocalCase &scene, const std::string &prefix, int round) {
    struct Arm {
        const char *label;
        const Problem &hard;
        Field field;
        Mode mode;
        bool polish;

        /** @brief 核对实验表，绑定问题不使用全局场。
         * @return 实验模式与输入一致时为真。
         */
        bool isValid() const {
            return label && (bool(field) == (mode == Mode::Field)) && (!polish || field);
        }
    };
    const auto &geometry = scene.geometry;
    const std::array arms{
        Arm{"hull", *geometry.bound, {}, Mode::Hull, false},
        Arm{"imported", scene.workspace_problem, geometry.imported, Mode::Field, false},
        Arm{"shifted", scene.shifted, geometry.imported, Mode::Field, false},
        Arm{"native", scene.workspace_problem, geometry.native, Mode::Field, true}
    };
    for (std::size_t slot = 0; slot < arms.size(); ++slot) {
        const auto &arm = arms[(slot + round) % arms.size()];
        if (!arm.isValid()) {
            throw std::logic_error("invalid local arm");
        }
        Progress current;
        const auto start = nav::Clock::now();
        const Request request{arm.mode, opt::Budget{}.evaluations, true, false, 0};
        compete(scene.map, scene.query, arm.hard, arm.field, request, current);
        const double base_ms = Milliseconds(nav::Clock::now() - start).count();
        writeLocal(scene, prefix, arm.label, current, base_ms);
        if (!arm.polish) {
            continue;
        }

        // 各组共用冷启动时间，附加评价预算相同，保护组只能接受余量不降的改善。
        const auto polish = [&](const char *label, bool adaptive, bool protect) {
            Progress next = current;
            const auto begin = nav::Clock::now();
            refine(scene.map, scene.query, adaptive ? Edit::Split : Edit::Preserve, extra_budget, protect, next);
            refine(scene.map, scene.query, adaptive ? Edit::Merge : Edit::Preserve, extra_budget, protect, next);
            const double extra_ms = Milliseconds(nav::Clock::now() - begin).count();
            writeLocal(scene, prefix, label, next, base_ms + extra_ms);
        };
        polish("fixed", false, false);
        polish("adaptive", true, false);
        polish("guarded", true, true);
    }
}

/** @brief 严格复用第三阶段每帧 24 方向及重复路线筛选。
 * @param frame 录包扫描序号。
 * @param map 原规格局部窗口。
 * @param origin 传感器位置（米）。
 * @param[out] planes 全部交叠平面。
 */
void local(int frame, const nav::MapView &map, const nav::Position &origin, std::ostream &planes) {
    constexpr int headings = 24;
    constexpr double target_m = 9;
    const nav::Settings settings;
    const auto age_ns = static_cast<std::uint64_t>(settings.evidence_s * nav::ns_per_s);
    const nav::Query body{map.stampNs(), age_ns, settings.half_extent_m};
    std::vector<nav::Path> guides;
    for (int ray = 0; ray < headings; ++ray) {
        const double angle = ray * 2 * std::acos(-1.0) / headings;
        const nav::Position direction(std::cos(angle), std::sin(angle), 0);
        const auto guide = searchGuide(map, body, origin, origin + target_m * direction);
        if (!guide) {
            throw std::runtime_error("lost local route");
        }
        if (std::find(guides.begin(), guides.end(), guide->points_m) != guides.end()) {
            continue;
        }

        guides.push_back(guide->points_m);
        const auto problem = freeProblem(guide->points_m, workspace(map, body));
        LocalCase scene{map, body, {}, problem, shift(problem)};
        addControl(map, body, *guide, scene.geometry);
        scene.geometry.native = generateField(map, body, guide->points_m);
        if (!scene.isValid()) {
            throw std::runtime_error("lost control geometry");
        }
        const auto key = std::to_string(frame) + "," + std::to_string(ray) + ",";
        exportPlanes(planes, key, *scene.geometry.bound, scene.shifted);
        for (int round = 0; round <= repeats; ++round) {
            repeat(scene, round ? key + std::to_string(round) + "," : std::string{}, round);
        }
    }
}
}
}

/** @brief 测量局部轨迹与原始交叠的几何关系。
 * @param argc 程序名、扫描文件和逐面输出路径。
 * @param argv 调用期借用的参数表。
 * @return 完成返回零，证据或写入错误返回非零。
 */
int main(int argc, char **argv) {
    constexpr int arguments = 3;
    constexpr int scan_index = 1;
    constexpr int planes_index = 2;
    if (argc != arguments) {
        return EXIT_FAILURE;
    }
    try {
        std::ofstream planes(argv[planes_index]);
        planes.exceptions(std::ios::failbit | std::ios::badbit);
        planes << std::setprecision(17) << "frame,task,knot,nx,ny,nz,offset_m,initial_m,shifted_m\n";
        std::cout << std::setprecision(12)
                  << "frame,task,round,mode,elapsed_ms,evaluations,improvements,margin_rejects,"
                     "pieces,knot_excess_m,status,best_step,duration_s,length_m,snap,physical,"
                     "peak_v,peak_a,peak_j,extra_m,outside_m\n";
        forest::replay(argv[scan_index], [&](int frame, const auto &map, const auto &origin) {
            forest::local(frame, map, origin, planes);
        });
        planes.close();
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
