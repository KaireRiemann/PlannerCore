#include "global_history_map/history_storage.hpp"
#include "map_manager/frontier_session.hpp"
#include <sys/resource.h>
#include <chrono>
#include <filesystem>
#include <iostream>

using namespace mapping::beams;
using namespace history;
namespace {
constexpr double width_m = 0.25;
constexpr int positive_z = 5;
constexpr int faces_per_plane = N * N;
constexpr size_t geometry_cache = 8;
constexpr int window_blocks = 3;

struct Plane {
    Box window{};
    std::vector<Delta> cells;
    std::vector<Rating> samples;
    double center_x_m = 0;
    /** @brief 检查一个合成平面是否有完整的一层有向面。
     * @return 体素和方向采样均覆盖全层时为真。
     */
    bool isValid() const {
        return valid(window) && cells.size() == faces_per_plane && samples.size() == cells.size();
    }
};

/** @brief 每前进一个块加入一个自由平面，提供合成的 +Z 子面覆盖。
 * @param block_x 世界块 X 坐标。
 * @return 三块长的窗口、输入分类和合成评估结果，不模拟光学测距。
 */
Plane plane(int block_x) {
    constexpr int half_window = window_blocks / 2;
    Plane data;
    data.window = {{(block_x - half_window) * N, 0, 0}, {(block_x + half_window + 1) * N, N, N}};
    data.center_x_m = (block_x + 0.5) * N * width_m;
    for (int x = 0; x < N; ++x) {
        for (int y = 0; y < N; ++y) {
            const Index cell{block_x * N + x, y, 0};
            data.cells.push_back({cell, State::Free});
            Rating row;
            row.face = {cell, positive_z};
            row.evidence.empty_mask = full_mask;
            data.samples.push_back(row);
        }
    }
    return data;
}

/** @brief 同一平面上构造三个相互独立的视点，额外重复一次，检查写入去重。
 * @param[in,out] session 本次实验唯一的观测写者。
 * @param data 已提交的自由平面。
 */
void observe(FrontierSession &session, const Plane &data) {
    const auto revision = session.move(data.window);
    constexpr double baseline_m = 3.;
    constexpr double center_y_m = N * width_m / 2;
    constexpr double sensor_z_m = -2;
    const auto initial = session.stats().writes;
    for (double offset_m : {0., baseline_m, -baseline_m, -baseline_m}) {
        auto rows = data.samples;
        session.apply(rows, Vec(data.center_x_m, center_y_m + offset_m, sensor_z_m), revision);
    }
    constexpr size_t independent_views = 3;
    if (session.stats().writes != initial + independent_views ||
        session.stats().resident_faces > faces_per_plane * window_blocks) {
        throw std::runtime_error("unexpected writes or unbounded residency");
    }
}

/** @brief 重新打开单写库并检查首尾块的休眠记录。
 * @param path 本次实验文件。
 * @param blocks 世界块数量。
 * @param enabled 本组是否写入观测。
 */
void verify(const std::string &path, int blocks, bool enabled) {
    History db(path, "scale", geometry_cache);
    for (int block_x : {0, blocks - 1}) {
        const auto page = db.viewStore().load({block_x, 0, 0});
        if (page.size() != (enabled ? faces_per_plane : 0)) {
            throw std::runtime_error("missing persisted faces");
        }
        for (const auto &entry : page) {
            if (!entry.second.dormant) {
                throw std::runtime_error("missing persisted sleep");
            }
        }
    }
}
} // namespace

/** @brief 以独立进程测量 Linux 峰值 RSS、关库后文件大小和逻辑写次数。
 * @param argc 程序名及三个输入参数。
 * @param argv 系统提供，进程生命周期有效，依次为新库路径、块数、geometry 或 views。
 * @return 完整执行返回零，参数错误或持久化不一致时抛异常。
 */
int main(int argc, char **argv) {
    enum Argument { Program, Database, Count, Mode, Required };
    if (argc != Required) {
        throw std::invalid_argument("frontier_scale NEW_DB N_BLOCKS geometry|views");
    }
    const std::string path = argv[Database];
    const int blocks = std::stoi(argv[Count]);
    const std::string mode = argv[Mode];
    const bool enabled = mode == "views";
    if (std::filesystem::exists(path) || blocks <= 0 || blocks >= bound / N - window_blocks ||
        (!enabled && mode != "geometry")) {
        throw std::invalid_argument("invalid scale experiment");
    }

    // 两组使用相同几何数据、滑动顺序和几何页预算，区别仅在于是否提交视点。
    SessionStats stats;
    using Clock = std::chrono::steady_clock;
    const auto begin = Clock::now();
    {
        History db(path, "scale", geometry_cache);
        std::optional<FrontierSession> session;
        if (enabled) {
            session.emplace(db.viewStore(), Policy{}, width_m);
        }
        for (int block_x = 0; block_x < blocks; ++block_x) {
            const auto data = plane(block_x);
            if (!data.isValid()) {
                throw std::runtime_error("invalid plane");
            }
            db.commit(data.cells);
            if (session) {
                observe(*session, data);
                stats = session->stats();
            }
        }
    }

    // 计时含 FULL 同步和关库，不含冷读核验；峰值包含进程、SQLite 和核验工作集。
    const auto elapsed_ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
    verify(path, blocks, enabled);
    rusage usage{};
    if (getrusage(RUSAGE_SELF, &usage) != 0) {
        throw std::runtime_error("getrusage");
    }
    std::cout << mode << ',' << blocks << ',' << (enabled ? size_t(blocks) * faces_per_plane : 0) << ','
              << stats.resident_faces << ',' << stats.writes << ',' << std::filesystem::file_size(path)
              << ',' << usage.ru_maxrss << ',' << elapsed_ms << '\n';
    return 0;
}
