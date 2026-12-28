#include <boundary_mapping/mapping_runtime.hpp>
#include "config/ray_updates.hpp"
#include "local_probability_map/raycast.hpp"
#include "cloud_callback.hpp"
#include "window_display.hpp"
#include "beam_monitor.hpp"
#include <message_filters/subscriber.h>
#include <message_filters/time_synchronizer.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2_ros/transform_broadcaster.h>
#include <ros/ros.h>

namespace mapping {
/** @brief 将世界格心转换为旧版 XYZ 浮点调试点云，无订阅者时不分配。
 * @param[in,out] pub 当前组件拥有的发布器。
 * @param header 原扫描头。
 * @param cells 同一分辨率的世界格号。
 * @param resolution_m 对应层的体素边长（m）。
 */
void publish(ros::Publisher &pub, const std_msgs::Header &header,
             const std::vector<Index> &cells, double resolution_m) {
    if (!pub.getNumSubscribers()) {
        return;
    }
    Cloud message;
    message.header = header;
    message.height = 1;
    sensor_msgs::PointCloud2Modifier modifier(message);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(cells.size());

    // 对空列表也发布同戳帧，供下游精确配对。
    if (!cells.empty()) {
        sensor_msgs::PointCloud2Iterator<float> xyz(message, "x");
        for (const auto &grid : cells) {
            for (std::size_t axis = 0; axis < grid.size(); ++axis) {
                xyz[axis] = (grid[axis] + 0.5) * resolution_m;
            }
            ++xyz;
        }
    }
    pub.publish(message);
}

class MappingRuntime::Impl {
    Sink sink_;
    bool log_frame_stats_ = true;
    bool has_body_velocity_ = false;
    bool retain_static_evidence_ = false;
    bool retain_static_hits_ = false;
    planning::StaticHold static_hold_ = planning::StaticHold::Disabled;
    std::shared_ptr<const planning::MapView> previous_static_;
    std::string map_id_;
    ros::NodeHandle nh, priv{"~"};
    static constexpr size_t axis_x = 0, axis_y = 1, axis_z = 2;
    static constexpr int cloud_depth = 8;
    static constexpr int sync_depth = 64;
    message_filters::Subscriber<Cloud> cloud{nh, "cloud", cloud_depth};
    message_filters::Subscriber<Odom> odom{nh, "odom", sync_depth};
    message_filters::TimeSynchronizer<Cloud,Odom> sync{cloud, odom, sync_depth};
    ros::Publisher occ = priv.advertise<Cloud>("occupied", 1);
    ros::Publisher free = priv.advertise<Cloud>("free", 1);
    ros::Publisher weak = priv.advertise<Cloud>("weak_occupied", 1);
    ros::Publisher hit = priv.advertise<Cloud>("observed_hit", 1);
    ros::Publisher clear = priv.advertise<Cloud>("observed_clear", 1);
    ros::Publisher shadow = priv.advertise<Cloud>("observed_shadow", 1);
    ros::Publisher fine_occ = priv.advertise<Cloud>("fine_occupied", 1);
    ros::Publisher frontier = priv.advertise<Cloud>("frontier", 1);
    ros::Publisher archive_occ = priv.advertise<Cloud>("history_occupied", 1);
    ros::Publisher archive_free = priv.advertise<Cloud>("history_free", 1);
    ros::Publisher archive_frontier = priv.advertise<Cloud>("history_frontier", 1);
    ros::Publisher global_occ = priv.advertise<Cloud>("global_occupied", 1);
    ros::Publisher window = priv.advertise<visualization_msgs::MarkerArray>("window", 1);
    WindowDisplay display;
    std::unique_ptr<tf2_ros::TransformBroadcaster> forest_tf;
    ros::WallTime next_snapshot;
    std::unique_ptr<Mapper> map;
    std::unique_ptr<BeamMonitor> monitor;
    Point extrinsic{};
    std::string frame;
    ros::Time last;
    unsigned frames = 0;

    /** @brief 按需导出合格穿越、真实命中和单独的遮挡证据。
     * @param header 生成观测的原始扫描头。
     */
    void showObservations(const std_msgs::Header &header) {
        const auto *observed = map->observations().frame();
        const bool show_hit = hit.getNumSubscribers();
        const bool show_clear = clear.getNumSubscribers();
        if (observed && (show_hit || show_clear)) {
            std::vector<Index> ends, passes;
            observed->forEachObserved([&](Index index, Evidence evidence) {
                if (show_hit && evidence.hit) {
                    ends.push_back(index);
                }
                if (show_clear && evidence.clearVote()) {
                    passes.push_back(index);
                }
            });
            publish(hit, header, ends, observed->resolution());
            publish(clear, header, passes, observed->resolution());
        }

        // 遮挡见证惰性生成，仅在单写线程上访问。
        if (observed && shadow.getNumSubscribers()) {
            std::vector<Index> blocked;
            observed->forEachOccluded([&](Index index) {
                blocked.push_back(index);
            });
            publish(shadow, header, blocked, observed->resolution());
        }
        if (const auto *fine = map->fineMap(); fine && fine_occ.getNumSubscribers()) {
            showFine(header, *fine);
        }
    }

    /** @brief 仅发布细窗占据，不改变父格概率。
     * @param header 同步扫描头。
     * @param fine 当前帧细层，调用期间有效。
     */
    void showFine(const std_msgs::Header &header, const FineMap &fine) {
        const auto box = fine.grid().window();
        std::vector<Index> cells;
        for (int x = box.lo[axis_x]; x < box.hi[axis_x]; ++x) {
            for (int y = box.lo[axis_y]; y < box.hi[axis_y]; ++y) {
                for (int z = box.lo[axis_z]; z < box.hi[axis_z]; ++z) {
                    if (fine.local({x, y, z}) == State::Occupied) {
                        cells.push_back({x, y, z});
                    }
                }
            }
        }
        publish(fine_occ, header, cells, fine.resolution());
    }

    /** @brief 单写线程交付融合快照，静态模式只保留上次快照，不链接整条历史。
     * @param mapping_ms 当前扫描融合墙钟毫秒，不含冻结。
     * @param odom 与扫描同戳的机体位姿，世界系米及单位四元数。
     */
    void submit(const Odom &odom, double mapping_ms) {
        if (!sink_) {
            return;
        }
        const auto &position = odom.pose.pose.position;
        const auto &rotation = odom.pose.pose.orientation;
        planning::MapSample sample;
        sample.map_id = map_id_;
        sample.frame_id = frame;
        sample.position_m = {position.x, position.y, position.z};
        sample.orientation = Eigen::Quaterniond(rotation.w, rotation.x, rotation.y, rotation.z).normalized();
        if (has_body_velocity_) {
            const auto &body = odom.twist.twist.linear;
            sample.velocity_m_s = sample.orientation * planning::Position(body.x, body.y, body.z);
        }
        sample.mapping_ms = mapping_ms;
        const auto start = ros::WallTime::now();
        sample.view = std::make_shared<const planning::MapView>(
            *map, previous_static_.get(), static_hold_, retain_static_hits_);
        sample.snapshot_ms = (ros::WallTime::now() - start).toSec() * 1e3;
        if (retain_static_evidence_) {
            previous_static_ = sample.view;
        }
        if (!sample.isValid()) {
            throw std::runtime_error("invalid synchronized map sample");
        }
        sink_(std::move(sample));
    }

    /** @brief 主线程按严格递增的扫描时间融合，成功后才交付地图版本。
     * @param c ROS 共享的非空注册点云，时间为激光末时刻。
     * @param o ROS 共享的非空同戳机体位姿，坐标系必须一致。
     */
    void update(const Cloud::ConstPtr &c, const Odom::ConstPtr &o) {
        // 联合模式要求非零的观测时刻，拒收重复帧和时间回退。
        if ((frames && c->header.stamp <= last) || (sink_ && c->header.stamp.isZero())) {
            ROS_WARN("Invalid scan time, skipping");
            return;
        }
        Scan scan;
        try {
            scan = decode(*c, *o, frame, extrinsic);
        } catch (const std::invalid_argument &error) {
            ROS_ERROR_THROTTLE(1.0, "%s", error.what());
            return;
        }

        // 先完成地图写入，再冻结交付，避免调试图层遍历延迟规划读取。
        const auto start = ros::WallTime::now();
        const auto stats = map->integrate(scan.origin, scan.points, c->header.stamp.toNSec());
        last = c->header.stamp;
        ++frames;
        submit(*o, (ros::WallTime::now() - start).toSec() * 1e3);
        if (monitor) {
            monitor->submit(*map, *o);
        }

        // 可视化与性能统计只读取本帧。
        showObservations(c->header);
        if (forest_tf) {
            geometry_msgs::TransformStamped transform;
            transform.header = o->header;
            transform.child_frame_id = "forest_body";
            const auto &pose = o->pose.pose;
            transform.transform.translation.x = pose.position.x;
            transform.transform.translation.y = pose.position.y;
            transform.transform.translation.z = pose.position.z;
            transform.transform.rotation = pose.orientation;
            forest_tf->sendTransform(transform);
        }
        if (log_frame_stats_) {
            report(stats);
        }
        showMap(c->header, *o, scan.origin);
    }

    /** @brief 保留独立建图回放的逐帧计数与耗时日志。
     * @param stats 本次融合统计，耗时单位 ms。
     */
    void report(const Stats &stats) const {
        ROS_INFO("frame=%u rays=%zu hits=%zu transitions=%zu changed=%zu shift=%d restored=%zu "
                 "near_passes=%zu handoffs=%zu rays_ms=%.3f pass_cells=%zu fast_skips=%zu "
                 "sort_ms=%.3f simd_packets=%zu block_runs=%zu",
                 frames, stats.rays, stats.hits, stats.transitions, stats.written.voxels,
                 int(stats.shifted), stats.restored, stats.near_parent_passes, stats.handoffs,
                 stats.ray_ms + stats.fine_ray_ms, stats.pass_cells + stats.fine_pass_cells,
                 stats.fast_skips + stats.fine_fast_skips, stats.sort_ms, stats.simd_packets,
                 stats.block_runs);
    }

    /** @brief 根据订阅生成局部与历史图层，沿用建图时间。
     * @param header 同步扫描头。
     * @param odom 同帧机体里程计。
     * @param origin_m 雷达光心，世界系米。
     */
    void showMap(const std_msgs::Header &header, const Odom &odom, const Point &origin_m) {
        const auto box = map->window();
        const double resolution_m = map->config().resolution;
        if (window.getNumSubscribers()) {
            window.publish(display.draw(odom, origin_m, box, resolution_m, map->fineMap()));
        }
        if (global_occ.getNumSubscribers() && ros::WallTime::now() >= next_snapshot) {
            constexpr size_t limit = 300000;
            constexpr double snapshot_period_s = 1.0;
            auto cells = map->historyMap().occupiedSnapshot(limit + 1);
            if (cells.size() > limit) {
                ROS_WARN_THROTTLE(10, "Global display limited to 300000 occupied cells");
                cells.resize(limit);
            }
            publish(global_occ, header, cells, resolution_m);
            next_snapshot = ros::WallTime::now() + ros::WallDuration(snapshot_period_s);
        }

        // 调试历史只在窗口外多读一圈块，避免挤占融合线程。
        showLocal(header, box, resolution_m);
        Box archive = box;
        for (auto &value : archive.lo) {
            value -= N;
        }
        for (auto &value : archive.hi) {
            value += N;
        }
        showArchive(header, archive, resolution_m);
    }

    /** @brief 仅为实际订阅者遍历实时概率。
     * @param header 当前扫描时间和世界坐标系。
     * @param box 半开粗格窗口。
     * @param resolution_m 粗格边长（m）。
     */
    void showLocal(const std_msgs::Header &header, Box box, double resolution_m) {
        if (frontier.getNumSubscribers()) {
            publish(frontier, header, map->frontierCells(box), resolution_m);
        }
        const bool want_occ = occ.getNumSubscribers();
        const bool want_free = free.getNumSubscribers();
        const bool want_weak = weak.getNumSubscribers();
        if (!want_occ && !want_free && !want_weak) {
            return;
        }

        // 弱占据仅指仍未分类但偏向占据的格。
        std::vector<Index> occupied_cells, free_cells, weak_cells;
        const auto collect = [&](const Index &index) {
            const float odds = map->logOdds(index);
            const auto state = map->config().model.classify(odds);
            if (want_occ && state == State::Occupied) {
                occupied_cells.push_back(index);
            }
            if (want_free && state == State::Free) {
                free_cells.push_back(index);
            }
            if (want_weak && state == State::Unknown && odds > 0) {
                weak_cells.push_back(index);
            }
        };
        for (int x = box.lo[axis_x]; x < box.hi[axis_x]; ++x) {
            for (int y = box.lo[axis_y]; y < box.hi[axis_y]; ++y) {
                for (int z = box.lo[axis_z]; z < box.hi[axis_z]; ++z) {
                    collect({x, y, z});
                }
            }
        }
        publish(occ, header, occupied_cells, resolution_m);
        publish(free, header, free_cells, resolution_m);
        publish(weak, header, weak_cells, resolution_m);
    }

    /** @brief 从历史段恢复订阅的已确认分类与前沿。
     * @param header 同步扫描头。
     * @param box 外扩后的半开粗格窗口。
     * @param resolution_m 粗格边长（m）。
     */
    void showArchive(const std_msgs::Header &header, Box box, double resolution_m) {
        if (archive_frontier.getNumSubscribers()) {
            publish(archive_frontier, header, map->frontierCells(box), resolution_m);
        }
        const bool want_occ = archive_occ.getNumSubscribers();
        const bool want_free = archive_free.getNumSubscribers();
        if (!want_occ && !want_free) {
            return;
        }

        // 历史段的 z 上界不含在区间内。
        std::vector<Index> occupied_cells, free_cells;
        for (const auto &run : map->historyMap().known(box)) {
            const bool occupied = run.value == State::Occupied;
            if ((occupied && !want_occ) || (!occupied && !want_free)) {
                continue;
            }
            auto &cells = occupied ? occupied_cells : free_cells;
            for (Index index = run.begin; index[axis_z] < run.end_z; ++index[axis_z]) {
                cells.push_back(index);
            }
        }
        publish(archive_occ, header, occupied_cells, resolution_m);
        publish(archive_free, header, free_cells, resolution_m);
    }
public:
    /** @brief 在 ROS 主线程解析参数，建立地图及同时间戳回调。
     * @details 雷达外参平移为米。非法配置抛异常；向量指令不可用时提示回退。
     * @param sink 可选的同步只读地图接收器，生命周期与组件一致。
     */
    explicit Impl(Sink sink) : sink_(std::move(sink)) {
        // 显式选择射线调度，保持未开启双层的行为。

        std::string path, id;
        std::vector<double> translation_m;
        log_frame_stats_ = priv.param("log_frame_stats", true);
        Config cfg;
        const int depth = priv.param("observation_frames", 4);
        if (depth < 0 || depth > 8 || (sink_ && !depth)) {
            throw std::invalid_argument("need 0..8 observation frames, at least one for planning");
        }
        cfg.observation_frames = size_t(depth);
        priv.param("min_chord_fraction", cfg.min_chord_fraction, cfg.min_chord_fraction);
        priv.param("fine_grid", cfg.fine_grid, false);
        priv.param("hierarchical_raycast", cfg.hierarchical_raycast, true);
        cfg.ray_updates = parseRayUpdates(priv.param<std::string>("ray_updates", "block"));
        if (requestsSimd(cfg.ray_updates)) {
            if (!cfg.fine_grid || !cfg.hierarchical_raycast) {
                ROS_WARN("SIMD traversal is only active with fine_grid and hierarchical_raycast");
            } else if (!simdAvailable()) {
                ROS_WARN("SIMD unavailable on this build or CPU, using block");
            } else if (cfg.ray_updates == RayUpdates::SimdRefill) {
                ROS_INFO("SIMD dynamic lane refill enabled");
            }
        }

        // 配置发布与地图存储，随后注册单写回调。
        retain_static_evidence_ = priv.param("retain_static_evidence", false);
        if (retain_static_evidence_ && cfg.fine_grid) {
            throw std::invalid_argument("static evidence requires a single resolution");
        }
        retain_static_hits_ = priv.param("retain_static_hits", false);
        if (retain_static_hits_ && !retain_static_evidence_) {
            throw std::invalid_argument("static hit retention requires consecutive static snapshots");
        }
        if (priv.param("hold_static_near_field", false)) {
            if (!retain_static_evidence_) {
                throw std::invalid_argument("near-field hold requires static snapshot retention");
            }
            static_hold_ = planning::StaticHold::SensorNeighborhood;
        }
        has_body_velocity_ = priv.param("has_body_velocity", false);
        if (priv.param("publish_forest_tf", false)) {
            forest_tf = std::make_unique<tf2_ros::TransformBroadcaster>();
        }
        priv.param<std::string>("frame", frame, "world");
        priv.param("resolution", cfg.resolution, cfg.resolution);
        priv.param("range", cfg.range, cfg.range);

        // 传感器可以位于中心块的任一边缘，只有两侧完整的块能计入保证半径。
        const double radius_m = priv.param("horizontal_radius_m", 0.0);
        constexpr int max_side_blocks = 31;
        if (!std::isfinite(radius_m) || radius_m < 0 || !(cfg.resolution > 0.0)) {
            throw std::invalid_argument("invalid horizontal coverage");
        }
        if (radius_m > 0.0) {
            const double side = std::ceil(radius_m / (history::N * cfg.resolution));
            if (!(side >= 1 && side <= max_side_blocks)) {
                throw std::invalid_argument("requested horizontal window exceeds 63 blocks");
            }
            const int width = 2 * static_cast<int>(side) + 1;
            cfg.blocks = {width, width, cfg.blocks.back()};
        }

        priv.param("blind", cfg.blind, cfg.blind);
        int cache_blocks = 256;
        priv.param("cache_blocks", cache_blocks, cache_blocks);
        if (cache_blocks < 0) {
            throw std::invalid_argument("negative cache size");
        }
        cfg.cache_blocks = size_t(cache_blocks);
        if (!priv.getParam("database", path) || path.empty() || !priv.getParam("map_id", id) ||
            id.empty() || !priv.getParam("lidar_translation", translation_m) ||
            translation_m.size() != extrinsic.size() || frame.empty()) {
            throw std::invalid_argument("need database, map_id and lidar_translation[3]");
        }
        for (double value_m : translation_m) {
            if (!std::isfinite(value_m)) {
                throw std::invalid_argument("invalid lidar translation");
            }
        }
        std::copy(translation_m.begin(), translation_m.end(), extrinsic.begin());
        map_id_ = id;
        map = std::make_unique<Mapper>(cfg, path, id + "/" + frame);
        if (priv.param("beam_observation", false)) {
            monitor = std::make_unique<BeamMonitor>(priv, cfg, extrinsic, map->viewStore());
        }
        sync.registerCallback(
            boost::bind(&Impl::update, this, boost::placeholders::_1, boost::placeholders::_2));
        ROS_INFO("Waiting for exact cloud/odom pairs in %s", frame.c_str());
    }
};

MappingRuntime::MappingRuntime(Sink sink) : impl_(std::make_unique<Impl>(std::move(sink))) {}

MappingRuntime::~MappingRuntime() = default;

} // namespace mapping
