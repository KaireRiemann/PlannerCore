#include "config/ray_updates.hpp"
#include "map_manager/cloud_callback.hpp"
#include "tests/forest_audit.hpp"
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>

using namespace mapping;
namespace fs = std::filesystem;
/** @brief 在单线程中按录包时间匹配世界系点云与里程计，记录逐帧性能及观测。
 * @param argc 包括程序名在内的命令行参数数量。
 * @param argv 由进程持有的非空字符串数组，调用期间有效；平移和切片高度单位为米。
 * @return 完整回放返回 0，参数缺失返回 2，异常或不完整回放返回 1。
 */
int main(int argc, char **argv) try {
    // 解析显式策略，默认保留原分层参考路径。
    enum Argument { Program, Bag, Output, CloudTopic, OdomTopic, Tx, Ty, Tz, SliceZ, FirstOption };
    enum Axis { X, Y, Z };
    const std::string mode_prefix = "--ray-updates=";
    Config cfg;
    cfg.ray_updates = RayUpdates::Direct; // 保持 --hierarchical 作为原始基准
    constexpr int forest_frames = 61;
    constexpr int beam_demo_frames = 80;
    std::optional<int> expected_frames;
    for (int index = FirstOption; index < argc; ++index) {
        const std::string arg = argv[index];
        if (arg == "--forest" || arg == "--beam-demo") {
            if (expected_frames) {
                throw std::invalid_argument("choose one replay fixture");
            }
            expected_frames = arg == "--forest" ? forest_frames : beam_demo_frames;
        } else if (arg == "--fine" || arg == "--hierarchical") {
            cfg.fine_grid = true;
            cfg.hierarchical_raycast = arg == "--hierarchical";
        } else if (arg == "--no-observations") {
            cfg.observation_frames = 0;
        } else if (arg.rfind(mode_prefix, 0) == 0) {
            cfg.ray_updates = parseRayUpdates(arg.substr(mode_prefix.size()));
        } else {
            throw std::invalid_argument("unknown option " + arg);
        }
    }
    if (argc < FirstOption) {
        std::cerr
            << "usage: mapping_replay bag NEW_OUT_DIR cloud_topic odom_topic tx ty tz slice_z_m "
               "[--forest | --beam-demo] [--fine | --hierarchical] "
               "[--ray-updates=direct|block|saturated|sorted|simd|simd_refill] [--no-observations]\n";
        return 2;
    }
    if (cfg.ray_updates != RayUpdates::Direct && (!cfg.fine_grid || !cfg.hierarchical_raycast)) {
        throw std::invalid_argument("--ray-updates requires --hierarchical");
    }
    const Point offset{std::stod(argv[Tx]), std::stod(argv[Ty]), std::stod(argv[Tz])};

    // 建立精确时间戳索引，审计只在固定森林输入下启用。
    ros::Time::init();
    rosbag::Bag bag(argv[Bag], rosbag::bagmode::Read);
    std::map<ros::Time, Odom::ConstPtr> poses;
    for (const auto &msg : rosbag::View(bag, rosbag::TopicQuery(argv[OdomTopic]))) {
        auto o = msg.instantiate<Odom>();
        if (o) {
            poses[o->header.stamp] = o;
        }
    }
    if (poses.empty()) {
        throw std::runtime_error("no odometry");
    }
    fs::path out(argv[Output]);
    if (!fs::create_directories(out)) {
        throw std::runtime_error("use a new output directory");
    }
    std::unique_ptr<audit::ForestAudit> reference;
    if (expected_frames) {
        constexpr double ForestBlindM = 0.2;
        constexpr double ForestRangeM = 12;
        constexpr size_t ForestCacheBlocks = 32;
        cfg.blind = ForestBlindM;
        cfg.range = ForestRangeM;
        cfg.cache_blocks = ForestCacheBlocks;
        reference = std::make_unique<audit::ForestAudit>(out / "audit.csv");
    }
    Mapper map(cfg, (out / "history.sqlite").string(), "replay/world");
    const int slice_z = map.grid({0, 0, std::stod(argv[SliceZ])})[Z];

    // 射线耗时包含调度、轨迹分配和提交，不含审计或磁盘报表。
    std::ofstream log(out / "frames.csv"), planes(out / "slice.bin", std::ios::binary);
    std::ofstream evidence(out / "observations.csv");
    evidence.exceptions(std::ios::failbit | std::ios::badbit);
    evidence << "frame,stamp_ns,hit_cells,mixed_cells,clear_cells,grazed_cells,prior_free_hits,bytes,"
                "fine_bytes,fine_shift,fine_visits,fine_fused,fine_ms,fine_ray_ms,fine_rays,fine_hits,"
                "fine_counted,near_parent_passes,handoffs,pass_cells,fine_pass_cells,fast_skips,fine_"
                "fast_skips,sorted_rays,sort_ms,scratch_bytes,simd_rays,simd_packets,simd_slots,simd_"
                "active,block_runs,simd_refills\n";
    log.exceptions(std::ios::failbit | std::ios::badbit);
    planes.exceptions(std::ios::failbit | std::ios::badbit);
    log << "frame,stamp_ns,x,y,z,lo_x,lo_y,lo_z,nx,ny,slice_z,res,points,rays,hits,visits,counted,fused,"
           "transitions,changed,writes,shift,restored,blocks_with_frontier,faces,ms,slide_ms,ray_ms,"
           "fusion_ms,history_ms,audit_ms\n";

    // 同帧融合后再读取观测与历史，输出投票统计和切片。
    int frames = 0, unmatched = 0;
    size_t total = 0;
    ros::Time prev;
    for (const auto &msg : rosbag::View(bag, rosbag::TopicQuery(argv[CloudTopic]))) {
        auto cloud = msg.instantiate<Cloud>();
        if (!cloud) {
            throw std::runtime_error("wrong cloud type");
        }
        auto it = poses.find(cloud->header.stamp);
        if (it == poses.end()) {
            ++unmatched;
            continue;
        }
        if (frames && cloud->header.stamp <= prev) {
            throw std::runtime_error("non-increasing cloud time");
        }
        prev = cloud->header.stamp;
        auto scan = decode(*cloud, *it->second, "world", offset);

        // 只将建图调用计入 ms。
        auto start = std::chrono::steady_clock::now();
        auto stats = map.integrate(scan.origin, scan.points, prev.toNSec());
        double ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
        auto verify_start = std::chrono::steady_clock::now();
        if (reference) {
            reference->verify(frames, map, scan, stats);
        }
        double audit_ms =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - verify_start)
                .count();

        // 观测统计不得触发延迟遮挡构建。
        size_t hits = 0, mixed = 0, clear = 0, grazed = 0, appearing = 0;
        if (auto *observation = map.observations().frame()) {
            observation->forEachObserved([&](Index, Evidence e) {
                hits += e.hit;
                mixed += e.hit && e.crossed;
                clear += e.clearVote();
                grazed += !e.hit && !e.qualified;
                appearing += e.hit && e.before == State::Free;
            });
            if (observation->stampNs() != prev.toNSec() || hits != observation->hits().size() ||
                observation->shadowsBuilt()) {
                throw std::runtime_error("observation metadata mismatch");
            }
        }
        evidence << frames + 1 << ',' << prev.toNSec() << ',' << hits << ',' << mixed << ',' << clear
                 << ',' << grazed << ',' << appearing << ',' << map.observations().payloadBytes() << ','
                 << (map.fineMap() ? map.fineMap()->grid().observations().payloadBytes() : 0) << ','
                 << stats.fine_shifted << ',' << stats.fine_visits << ',' << stats.fine_fused << ','
                 << stats.fine_ms << ',' << stats.fine_ray_ms << ',' << stats.fine_rays << ','
                 << stats.fine_hits << ',' << stats.fine_counted << ',' << stats.near_parent_passes
                 << ',' << stats.handoffs << ',' << stats.pass_cells << ',' << stats.fine_pass_cells
                 << ',' << stats.fast_skips << ',' << stats.fine_fast_skips << ',' << stats.sorted_rays
                 << ',' << stats.sort_ms << ',' << stats.scratch_bytes << ',' << stats.simd_rays << ','
                 << stats.simd_packets << ',' << stats.simd_slots << ',' << stats.simd_active << ','
                 << stats.block_runs << ',' << stats.simd_refills << '\n';

        // 保存高度切片，供两种调度的字节级对照。
        constexpr uint8_t HitFlag = 1u << 2;
        constexpr uint8_t FrontierFlag = 1u << 3;
        constexpr uint8_t Outside = std::numeric_limits<uint8_t>::max();
        constexpr double ProbabilityScale = Outside - 1;
        auto window = map.window();
        int nx = window.hi[X] - window.lo[X], ny = window.hi[Y] - window.lo[Y];
        auto idx = [&](Index cell) { return (cell[X] - window.lo[X]) * ny + (cell[Y] - window.lo[Y]); };
        std::vector<uint8_t> flags(nx * ny), prob(nx * ny, Outside);
        for (auto point : scan.points) {
            double len = std::hypot(point[X] - scan.origin[X], point[Y] - scan.origin[Y],
                                    point[Z] - scan.origin[Z]);
            if (!(len > cfg.blind && len <= cfg.range)) {
                continue;
            }
            Index cell = map.grid(point);
            if (cell[Z] == slice_z && map.contains(cell)) {
                flags[idx(cell)] |= HitFlag;
            }
        }
        if (window.lo[Z] <= slice_z && slice_z < window.hi[Z]) {
            Box slab = window;
            slab.lo[Z] = slice_z;
            slab.hi[Z] = slice_z + 1;
            for (auto run : map.historyMap().known(slab)) {
                flags[idx(run.begin)] |= int(run.value);
            }
            for (int x = window.lo[X]; x < window.hi[X]; ++x) {
                for (int y = window.lo[Y]; y < window.hi[Y]; ++y) {
                    Index cell{x, y, slice_z};
                    prob[idx(cell)] =
                        uint8_t(std::lround(ProbabilityScale / (1. + std::exp(-map.logOdds(cell)))));
                }
            }
        }

        // 分页统计全局前沿，保持原有归档切片编码。
        constexpr int HorizontalDirections = 4;
        constexpr size_t PageSize = 128;
        int blocks = 0, faces = 0;
        std::optional<Block> cursor;
        for (;;) {
            auto page = map.historyMap().pending(cursor, PageSize);
            if (page.empty()) {
                break;
            }
            for (auto item : page) {
                cursor = item.block;
                ++blocks;
                faces += item.faces;
                auto block = item.block;
                if (block[Z] != blockOf({0, 0, slice_z})[Z] ||
                    !map.contains({N * block[X], N * block[Y], slice_z})) {
                    continue;
                }
                for (const auto &candidate : map.historyMap().candidates(block)) {
                    if (candidate.face.g[Z] == slice_z && candidate.face.dir < HorizontalDirections) {
                        flags[idx(candidate.face.g)] |= FrontierFlag;
                    }
                }
            }
        }
        planes.write(reinterpret_cast<char *>(flags.data()), flags.size());
        planes.write(reinterpret_cast<char *>(prob.data()), prob.size());
        log << ++frames << ',' << prev.toNSec() << ',' << std::setprecision(10);
        for (auto v : scan.origin) {
            log << v << ',';
        }
        for (auto v : window.lo) {
            log << v << ',';
        }
        log << nx << ',' << ny << ',' << slice_z << ',' << cfg.resolution << ',' << scan.points.size()
            << ',' << stats.rays << ',' << stats.hits << ',' << stats.visits << ',' << stats.counted
            << ',' << stats.fused << ',' << stats.transitions << ',' << stats.written.voxels << ','
            << stats.written.rows_written << ',' << stats.shifted << ',' << stats.restored << ','
            << blocks << ',' << faces << ',' << ms << ',' << stats.slide_ms << ',' << stats.ray_ms << ','
            << stats.fusion_ms << ',' << stats.history_ms << ',' << audit_ms << '\n';
        total += stats.written.voxels;
    }

    // 各场景独立验证规定帧数，禁止用截断数据生成对照。
    planes.close();
    log.close();
    std::cout << "frames=" << frames << " unmatched=" << unmatched << " changed=" << total << "\n";
    if (expected_frames && (frames != *expected_frames || unmatched)) {
        throw std::runtime_error("incomplete fixture replay");
    }
    return frames ? 0 : 1;
} catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
}
