#include "streaming/session.hpp"
#include "frontend/guide.hpp"
#include "io/replay.hpp"
#include "planning/flight.hpp"
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <map>

namespace forest {
namespace {
using Cohort = std::map<int, Stream>;

/** @brief 对照固定帧上的所有原始方向，删除同一帧逐点相等的重复引导。
 * @param map 初始帧地图。
 * @param body 米制物理机体。
 * @param origin 世界系初始位置（米）。
 * @return 已有原始连续证明的会话，未进入样本的方向打印到诊断流。
 */
Cohort makeCohort(const nav::MapView &map, const nav::Query &body, const nav::Position &origin) {
    constexpr int headings = 24;
    constexpr double target_m = 9;
    Cohort streams;
    std::vector<nav::Path> guides;
    for (int ray = 0; ray < headings; ++ray) {
        const double angle = ray * 2 * std::acos(-1.0) / headings;
        const nav::Position direction(std::cos(angle), std::sin(angle), 0);
        const auto guide = searchGuide(map, body, origin, origin + target_m * direction);
        if (!guide) {
            std::cerr << map.stampNs() << ',' << ray << ",search\n";
            continue;
        }
        if (std::find(guides.begin(), guides.end(), guide->points_m) != guides.end()) {
            continue;
        }
        guides.push_back(guide->points_m);
        if (!streams[ray].initialize(map, body, guide->points_m)) {
            std::cerr << map.stampNs() << ',' << ray << ",unverified\n";
            streams.erase(ray);
        }
    }
    return streams;
}

/** @brief 在连续帧上固定初始端点与时间，先处理旧队列再更换锚帧。
 * @param file 原始扫描文件。
 * @param round 独立回放轮次，用于交替执行顺序。
 */
void run(const std::string &file, int round) {
    constexpr int stationary = 10;
    constexpr int outbound = 34;
    int anchor = 0;
    Cohort streams;
    const nav::Settings settings;
    const auto age_ns = static_cast<std::uint64_t>(settings.evidence_s * nav::ns_per_s);
    replay(file, [&](int frame, const nav::MapView &map, const nav::Position &origin) {
        const nav::Query body{map.stampNs(), age_ns, settings.half_extent_m};
        for (auto &[ray, stream] : streams) {
            const auto stats = stream.step(map, body, (frame + ray + round) % 2 == 0);
            std::cout << round << ',' << anchor << ',' << frame << ',' << ray << ',' << stats.in_window
                      << ',' << stats.added << ',' << stats.removed << ',' << stats.invalidated << ','
                      << stats.clipped << ',' << stats.blocked << ',' << stats.restarted << ','
                      << stats.cold_ready << ',' << stats.warm_ready << ',' << stats.map_clear << ','
                      << stats.cold_clear << ',' << stats.reference_clear << ',' << stats.migrated_clear
                      << ',' << stats.pieces << ',' << stats.reused << ',' << stats.leaves << ','
                      << stats.retained << ',' << stats.capture_ms << ',' << stats.cold_ms << ','
                      << stats.update_ms << ',' << stats.proof_ms << ',' << stats.reuse_ms << '\n';
        }
        if (frame == stationary || frame == outbound) {
            anchor = frame;
            streams = makeCohort(map, body, origin);
        }
    }, true);
}
}
}

/** @brief 在独立进程中重复冻结历史轨迹的连续帧回放。
 * @param argc 程序和扫描路径两个参数。
 * @param argv 调用期借用的非空参数表。
 * @return 正常完成为零，复审冲突、输入错误等返回非零。
 */
int main(int argc, char **argv) {
    constexpr int expected_arguments = 2;
    constexpr int scan_index = 1;
    constexpr int repeats = 4;
    if (argc != expected_arguments) {
        std::cerr << "usage: forest_updates SCANS\n";
        return EXIT_FAILURE;
    }
    try {
        std::cout << std::setprecision(12)
                  << "round,anchor,frame,ray,in_window,added,removed,invalidated,clipped,blocked,"
                     "restarted,cold_ready,warm_ready,map_clear,cold_clear,reference_clear,migrated_clear,"
                     "pieces,reused,leaves,retained,capture_ms,cold_ms,update_ms,proof_ms,reuse_ms\n";
        for (int round = 1; round <= repeats; ++round) {
            forest::run(argv[scan_index], round);
        }
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
