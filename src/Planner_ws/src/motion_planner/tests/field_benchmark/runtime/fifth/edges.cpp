#include "routing/graph.hpp"
#include "runtime/fifth/common.hpp"
#include <iomanip>
#include <iostream>

namespace forest::fifth {
/** @brief 同一冻结证据上交替构造参考图及增量图，表外逐项核对。
 * @param file 森林扫描文件。
 * @param round 从一开始的重复轮次。
 */
void measureEdges(const std::string &file, int round) {
    EdgeCache cache;
    replay(file, [&](int frame, const auto &map, const auto &origin) {
        if (frame < first_frame) {
            return;
        }
        const auto body = envelope(map, reserve_m);
        std::optional<Roadmap> cold;
        std::optional<Roadmap> updated;
        const auto build = [&](auto &graph, EdgeCache *history) {
            const auto start = nav::Clock::now();
            graph.emplace(map, body, origin, history);
            return elapsed(start);
        };

        // 从同一锚帧开始，逐帧传递缓存。首帧为空缓存，不混入更新计时分布。
        const bool cold_first = (frame + round) % 2 == 0;
        double cold_ms = 0;
        if (cold_first) {
            cold_ms = build(cold, nullptr);
        }
        const double update_ms = build(updated, &cache);
        if (!cold_first) {
            cold_ms = build(cold, nullptr);
        }
        if (!cache.isValid() || !cold->matches(*updated)) {
            throw std::runtime_error("incremental graph diverged");
        }
        std::cout << round << ',' << frame << ',' << cold->size() << ',' << cache.checks << ','
                  << cache.hits << ',' << cold_ms << ',' << update_ms << '\n';
    }, true, Window::Global);
}
}

/** @brief 运行全局图维护对照。
 * @param argc 程序名及扫描文件。
 * @param argv 调用期借用的非空参数表。
 * @return 证据和图一致时返回零，回放或核对失败返回非零。
 */
int main(int argc, char **argv) {
    constexpr int file_index = 1;
    if (argc != file_index + 1) {
        return EXIT_FAILURE;
    }
    try {
        std::cout << std::setprecision(12) << "round,frame,vertices,checks,hits,cold_ms,update_ms\n";
        for (int round = 1; round <= forest::fifth::repeats; ++round) {
            forest::fifth::measureEdges(argv[file_index], round);
        }
    } catch (const std::exception &error) {
        std::cerr << error.what() << '\n';
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}
