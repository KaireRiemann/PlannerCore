#include "config/ray_updates.hpp"
#include "local_probability_map/raycast.hpp"
#include "map_manager/map_manager.hpp"
#include <chrono>
#include <iostream>
#include <random>

namespace {
using namespace mapping;
constexpr size_t Lanes = 8;
constexpr size_t WindowSlots = std::numeric_limits<uint64_t>::digits;
constexpr size_t StressPoints = WindowSlots * 512;
constexpr size_t WarmupFrames = 5;
constexpr size_t MeasuredFrames = 60;
constexpr double RangeM = 12.0;
constexpr double BlindM = 0.2;
constexpr Point OriginM{0.125, 0.125, 0.125};

/** @brief 在 Release 构建下也检查条件，失败抛异常。
 * @param condition 预期成立的条件。
 * @param message 差异说明，仅本次调用借用。
 */
void require(bool condition, const std::string &message) {
    if (!condition) {
        throw std::runtime_error(message);
    }
}

/** @brief 生成确定性的长短交错扫描，长射线先发以构造完成逆序。
 * @param long_per_packet 每八个连续输入的长射线数量，范围 0 至 8。
 * @param count 输入点数量。
 * @return 世界系端点（米），由调用方持有。
 */
std::vector<Point> makeCloud(size_t long_per_packet, size_t count) {
    std::mt19937 generator(20261218);
    std::uniform_real_distribution<double> jitter(-0.2, 0.2);
    std::vector<Point> cloud;
    cloud.reserve(count);

    // 长射线跨出细窗，短射线在近场结束。
    for (size_t index = 0; index < count; ++index) {
        if (index % Lanes < long_per_packet) {
            cloud.push_back({8.8 + jitter(generator), 5.9 + jitter(generator), 3.8 + jitter(generator)});
        } else {
            cloud.push_back(
                {0.65 + jitter(generator), 0.3 + jitter(generator), 0.25 + jitter(generator)});
        }
    }
    return cloud;
}

/** @brief 验证首回波、直接观测与跨帧投票，独占两帧以允许生成遮挡缓存。
 * @param fixed 固定批次参考观测。
 * @param dynamic 同一输入序列上的补位观测。
 */
void compareFrames(const ObservationManager &fixed, const ObservationManager &dynamic) {
    require(fixed.size() == dynamic.size(), "ring");
    if (!fixed.frame()) {
        return;
    }

    // 代表端点既影响当前帧输出，又决定后续按需遮挡。
    const auto &reference = *fixed.frame();
    const auto &actual = *dynamic.frame();
    require(reference.stampNs() == actual.stampNs(), "stamp");
    require(reference.hits().size() == actual.hits().size(), "sample count");
    for (size_t index = 0; index < reference.hits().size(); ++index) {
        const auto &expected = reference.hits()[index];
        const auto &sample = actual.hits()[index];
        require(expected.endpoint == sample.endpoint &&
                    expected.previous_log_odds == sample.previous_log_odds,
                "sample order");
    }

    // 核验混合格、饱和格及滑窗往返中的观测保留。
    size_t expected_cells = 0, actual_cells = 0;
    reference.forEachObserved([&](Index cell, Evidence expected) {
        const auto observed = actual.direct(cell);
        require(expected.hit == observed.hit && expected.crossed == observed.crossed &&
                    expected.qualified == observed.qualified && expected.before == observed.before,
                "evidence");
        const auto prior = fixed.votes(cell);
        const auto votes = dynamic.votes(cell);
        require(prior.clear == votes.clear && prior.hits == votes.hits && prior.grazed == votes.grazed &&
                    prior.mixed == votes.mixed && prior.covered == votes.covered &&
                    prior.last_hit_ns == votes.last_hit_ns && prior.last_clear_ns == votes.last_clear_ns,
                "votes");
        ++expected_cells;
    });
    actual.forEachObserved([&](Index, Evidence) { ++actual_cells; });
    require(expected_cells == actual_cells, "extra cells");

    std::vector<Index> fixed_shadows, dynamic_shadows;
    reference.forEachOccluded([&](Index cell) { fixed_shadows.push_back(cell); });
    actual.forEachOccluded([&](Index cell) { dynamic_shadows.push_back(cell); });
    require(fixed_shadows == dynamic_shadows, "shadows");
}

/** @brief 逐格核验本帧后验及观测，仅读取已完成提交的地图。
 * @tparam Grid Mapper 或细层 RollingBuffer。
 * @param fixed 固定批次参考层。
 * @param dynamic 相同分辨率的补位层。
 */
template <class Grid> void compareGrid(const Grid &fixed, const Grid &dynamic) {
    const Box window = fixed.window();
    require(window.lo == dynamic.window().lo && window.hi == dynamic.window().hi, "window");
    enum Axis : size_t { X, Y, Z };
    for (int z = window.lo[Z]; z < window.hi[Z]; ++z) {
        for (int y = window.lo[Y]; y < window.hi[Y]; ++y) {
            for (int x = window.lo[X]; x < window.hi[X]; ++x) {
                if (fixed.logOdds({x, y, z}) != dynamic.logOdds({x, y, z})) {
                    throw std::runtime_error("posterior");
                }
            }
        }
    }
    compareFrames(fixed.observations(), dynamic.observations());
}

/** @brief 检查调度前后有效工作量、交接与历史变化，空闲通道数允许变化。
 * @param fixed 固定调度统计。
 * @param dynamic 同帧补位统计。
 */
void compareStats(const Stats &fixed, const Stats &dynamic) {
    require(fixed.rays == dynamic.rays && fixed.hits == dynamic.hits && fixed.visits == dynamic.visits &&
                fixed.counted == dynamic.counted && fixed.fused == dynamic.fused &&
                fixed.pass_cells == dynamic.pass_cells,
            "coarse");
    require(fixed.fine_rays == dynamic.fine_rays && fixed.fine_hits == dynamic.fine_hits &&
                fixed.fine_visits == dynamic.fine_visits && fixed.fine_counted == dynamic.fine_counted &&
                fixed.fine_fused == dynamic.fine_fused &&
                fixed.fine_pass_cells == dynamic.fine_pass_cells,
            "fine");
    require(fixed.near_parent_passes == dynamic.near_parent_passes &&
                fixed.handoffs == dynamic.handoffs && fixed.block_runs == dynamic.block_runs &&
                fixed.simd_active == dynamic.simd_active,
            "handoff");
    require(fixed.transitions == dynamic.transitions && fixed.written.voxels == dynamic.written.voxels &&
                fixed.restored == dynamic.restored,
            "history");
}

/** @brief 构造同源测试配置，可重入。
 * @param mode 分层遍历调度模式。
 * @param blind_m 射线盲区（米）。
 * @param depth 观测留存帧数，零关闭。
 * @return 独立的地图配置。
 */
Config configured(RayUpdates mode, double blind_m = BlindM, size_t depth = 4) {
    Config config;
    config.range = RangeM;
    config.blind = blind_m;
    config.fine_grid = true;
    config.observation_frames = depth;
    config.ray_updates = mode;
    return config;
}

/** @brief 在两个互相隔离的内存地图中回放边界与补位用例。
 * @param blind_m 盲区（米），覆盖部分方向仅粗层的情况。
 * @param depth 留存帧数。
 */
void checkCases(double blind_m, size_t depth) {
    Mapper fixed(configured(RayUpdates::Simd, blind_m, depth), ":memory:", "fixed");
    Mapper dynamic(configured(RayUpdates::SimdRefill, blind_m, depth), ":memory:", "dynamic");
    uint64_t stamp_ns = 0;
    const auto sample = [&](Point origin_m, const std::vector<Point> &cloud) {
        ++stamp_ns;
        const Stats reference = fixed.integrate(origin_m, cloud, stamp_ns);
        const Stats current = dynamic.integrate(origin_m, cloud, stamp_ns);
        compareStats(reference, current);
        compareGrid(fixed, dynamic);
        compareGrid(fixed.fineMap()->grid(), dynamic.fineMap()->grid());
        require(simdAvailable() || (!current.simd_packets && !current.simd_refills), "unexpected SIMD");
        return current.simd_refills;
    };

    // 首槽长射线未完成时，其余通道应能多次复用。
    const size_t refills = sample(OriginM, makeCloud(1, WindowSlots * 2 + 1));
    if (simdAvailable() && blind_m == BlindM) {
        require(refills > Lanes, "no real lane reuse");
    }
    sample(OriginM, {});
    sample(OriginM, std::vector<Point>(WindowSlots + 1, OriginM));
    for (size_t tail = 0; tail <= Lanes; ++tail) {
        sample(OriginM, makeCloud(tail, WindowSlots + tail));
        sample(OriginM, makeCloud(1, tail));
    }

    // 连续空槽后混入负轴棱角、窗面附近的端点、异常点和重复回波。
    const std::vector<Point> faces{{-2, -2, -2},
                                   {4, 4, 4},
                                   {std::nextafter(4., 0.), 4, 4},
                                   {std::nextafter(4., 5.), 4, 4},
                                   {NAN, 0, 0},
                                   {0, INFINITY, 0},
                                   {12, 0, 0},
                                   {-12, 0, 0},
                                   {0.255, 0.235, 0.125},
                                   {0.35, 0.14, 0.125},
                                   {10, 0.125, 0.125},
                                   {2.125, 1.625, 0.125}};
    std::vector<Point> mixed(WindowSlots - 1, OriginM);
    for (size_t packet = 0; packet < Lanes; ++packet) {
        mixed.insert(mixed.end(), faces.begin(), faces.end());
    }
    for (double position_m : {0., 2., 4., -0.125, -4., 0.}) {
        sample({position_m, position_m, 0}, mixed);
    }
    sample(OriginM, std::vector<Point>(WindowSlots * 2, {10, 0.125, 0.125}));
    sample(OriginM, mixed);
}

/** @brief 输出一次已完成的测量，时延单位为毫秒，仅由基准主线程调用。
 * @param long_count 每个八点输入组的长射线数量。
 * @param frame_index 预热后的零基帧号。
 * @param mode 本帧的遍历方式。
 * @param elapsed_ms 完整 integrate 调用时长。
 * @param stats 此帧计数器。
 */
void report(size_t long_count, size_t frame_index, RayUpdates mode, double elapsed_ms,
            const Stats &stats) {
    const char *name = mode == RayUpdates::Simd ? "simd" : "simd_refill";
    std::cout << long_count << ',' << frame_index << ',' << name << ',' << stats.ray_ms << ','
              << elapsed_ms << ',' << stats.simd_active << ',' << stats.simd_slots << ','
              << stats.simd_refills << ',' << stats.scratch_bytes << '\n';
}

/** @brief 预热后交替执行同一份长短交错扫描，不将报表或差分检查计入耗时。
 * @param long_count 每八点内长射线个数，范围 0 至 8。
 */
void benchmark(size_t long_count) {
    Mapper fixed(configured(RayUpdates::Simd), ":memory:", "fixed");
    Mapper dynamic(configured(RayUpdates::SimdRefill), ":memory:", "dynamic");
    const auto cloud = makeCloud(long_count, StressPoints);

    for (size_t frame = 0; frame < WarmupFrames + MeasuredFrames; ++frame) {
        // 每种策略使用独立内存库和递增采样序号。
        const auto measure = [&](Mapper &mapper) {
            const auto start = std::chrono::steady_clock::now();
            const Stats stats = mapper.integrate(OriginM, cloud, frame + 1);
            const auto duration = std::chrono::steady_clock::now() - start;
            if (frame >= WarmupFrames) {
                const double elapsed_ms = std::chrono::duration<double, std::milli>(duration).count();
                report(long_count, frame - WarmupFrames, mapper.config().ray_updates, elapsed_ms, stats);
            }
            return stats;
        };

        // 每帧交换先后顺序，比较逻辑工作量，末帧额外逐格核验。
        const bool fixed_first = frame % 2 == 0;
        const Stats first = measure(fixed_first ? fixed : dynamic);
        const Stats second = measure(fixed_first ? dynamic : fixed);
        compareStats(first, second);
    }
    compareGrid(fixed, dynamic);
    compareGrid(fixed.fineMap()->grid(), dynamic.fineMap()->grid());
}
} // namespace

/** @brief 执行固定批次与动态补位差分检查或压力测量。
 * @param argc 参数数量，默认运行正确性检查。
 * @param argv 进程持有的非空参数数组，仅在本次调用期间借用。
 * @return 成功返回零，差异抛异常并使测试失败。
 */
int main(int argc, char **argv) {
    if (argc == 2 && std::string(argv[1]) == "--bench") {
        require(simdAvailable(), "SIMD unavailable");
        std::cout
            << "long_per_eight,frame,mode,ray_ms,ms,simd_active,simd_slots,simd_refills,scratch_bytes\n";
        for (size_t long_count : {size_t{1}, Lanes / 2, Lanes}) {
            benchmark(long_count);
        }
        return 0;
    }

    // 默认观测、较大盲区和关闭观测三种场景。
    require(parseRayUpdates("simd_refill") == RayUpdates::SimdRefill, "mode");
    checkCases(BlindM, 4);
    checkCases(2.5, 4);
    checkCases(BlindM, 0);
    std::cout << "Refill checks passed, hardware SIMD " << simdAvailable() << '\n';
}
