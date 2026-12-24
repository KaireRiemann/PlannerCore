#include "beam_monitor.hpp"
#include "map_manager/frontier_session.hpp"
#include <livox_ros_driver2/BeamFrame.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <condition_variable>
#include <thread>
#include <deque>

namespace mapping {
namespace {
using namespace beams;
using Frame = livox_ros_driver2::BeamFrame;
constexpr size_t queue_depth = 6;
constexpr uint64_t max_pose_interval_ns = 200000000;
constexpr uint64_t end_tolerance_ns = 5000000;
constexpr size_t max_samples = 400000;

struct Version {
    std_msgs::Header header;
    Pose pose;
    uint64_t revision = 0;
    Box window{};
    std::vector<Span> known;
    std::vector<Index> risks;
    /** @brief 检查快照与定位的采样时刻。
     * @return 有效世界系、位姿及非空窗口时为真。
     */
    bool isValid() const {
        return !header.frame_id.empty() && pose.isValid() && valid(window) &&
               header.stamp.toNSec() == pose.stamp_ns;
    }
};

/** @brief 解析独立的多视点评估参数，不改变原有建图配置。
 * @param priv 私有参数句柄。
 * @param config 粗地图量程、格宽和盲区。
 * @return 校验后的策略，非法范围抛异常。
 */
Policy readPolicy(ros::NodeHandle &priv, const Config &config) {
    Policy policy;
    policy.blind_m = config.blind;
    policy.range_m = config.range;
    priv.param("view_angle_deg", policy.angle_deg, policy.angle_deg);
    priv.param("view_baseline_m", policy.baseline_m, policy.baseline_m);
    policy.required_views = priv.param("required_views", int(policy.required_views));
    priv.param("view_coverage", policy.per_view_coverage, policy.per_view_coverage);
    priv.param("multi_coverage", policy.min_coverage, policy.min_coverage);
    priv.param("max_low_gain", policy.max_gain, policy.max_gain);
    priv.param("gain_depth_cells", policy.depth_cells, policy.depth_cells);
    const int budget = priv.param("frontier_cache_faces", int(policy.capacity));
    if (budget <= 0) {
        throw std::invalid_argument("frontier_cache_faces must be positive");
    }
    policy.capacity = size_t(budget);
    std::vector<int> lower, upper;
    if (priv.hasParam("task_min_cell") || priv.hasParam("task_max_cell")) {
        constexpr size_t axes = 3;
        if (!priv.getParam("task_min_cell", lower) || !priv.getParam("task_max_cell", upper) ||
            lower.size() != axes || upper.size() != axes) {
            throw std::invalid_argument("need task cell bounds");
        }
        policy.domain.emplace();
        std::copy(lower.begin(), lower.end(), policy.domain->lo.begin());
        std::copy(upper.begin(), upper.end(), policy.domain->hi.begin());
        checkBox(*policy.domain);
    }
    if (!policy.isValid()) {
        throw std::invalid_argument("invalid beam policy");
    }
    return policy;
}

/** @brief 检查原始批次时序、完整性与时钟质量，拒绝时不产生观测。
 * @param frame 原始传感器采样，包内偏移为 ns。
 * @param allow_host_time 是否明确接受主机接收时钟。
 * @return 校验通过时返回实际最后一束的时间戳（ns），失败为空。
 */
std::optional<uint64_t> lastStamp(const Frame &frame, bool allow_host_time) {
    if (frame.beams.empty() || frame.beams.size() > max_samples || frame.packet_gaps ||
        !frame.packet_count || (!frame.clock_synced && !allow_host_time) ||
        frame.header.stamp.isZero()) {
        return {};
    }
    uint32_t previous = 0;
    for (const auto &sample : frame.beams) {
        if (sample.offset_time_ns < previous || sample.offset_time_ns > max_pose_interval_ns) {
            return {};
        }
        previous = sample.offset_time_ns;
    }
    return frame.header.stamp.toNSec() + previous;
}

/** @brief 将一批球坐标对齐到覆盖完整采样区间的定位轨迹。
 * @param frame 实际原始方向样本。
 * @param poses 按时间递增的世界系机体轨迹。
 * @param mount 雷达到机体外参（米）。
 * @return 世界射线，缺位姿、时间断裂或角度非法时拒绝整批。
 */
std::optional<std::vector<Ray>> registerScan(const Frame &frame, const std::deque<Pose> &poses,
                                             const Eigen::Isometry3d &mount) {
    std::vector<Ray> rays;
    rays.reserve(frame.beams.size());
    auto last = poses.begin();
    constexpr unsigned quality_bits = 0x3f;
    for (const auto &beam : frame.beams) {
        const auto stamp_ns = frame.header.stamp.toNSec() + beam.offset_time_ns;
        while (last != poses.end() && last->stamp_ns < stamp_ns) {
            ++last;
        }
        if (last == poses.end()) {
            return {};
        }
        const auto first = last->stamp_ns == stamp_ns || last == poses.begin() ? last : std::prev(last);
        if (last->stamp_ns - first->stamp_ns > max_pose_interval_ns) {
            return {};
        }
        const auto transform = interpolate(*first, *last, stamp_ns, mount);
        if (!transform) {
            return {};
        }
        const auto ray = project(*transform, beam.theta_cdeg, beam.phi_cdeg, beam.depth_mm,
                                 (beam.tag & quality_bits) == 0);
        if (!ray) {
            return {};
        }
        rays.push_back(*ray);
    }
    return rays;
}

/** @brief 发布有向面中心及逐面指标，休眠面与可尝试面分开。
 * @param publisher 对应任务状态的 ROS 输出。
 * @param header 评估对应的地图版本时间（世界系）。
 * @param rows 只读评级，本函数不保留引用。
 * @param width_m 粗层格宽（米）。
 * @param selection 待发布状态，空值输出全部含已解决与范围外的面。
 */
void publishRatings(ros::Publisher &publisher, const std_msgs::Header &header,
                    const std::vector<Rating> &rows, double width_m, std::optional<Status> selection) {
    if (!publisher.getNumSubscribers()) {
        return;
    }
    Cloud cloud;
    cloud.header = header;
    cloud.height = 1;
    sensor_msgs::PointCloud2Modifier fields(cloud);
    using Field = sensor_msgs::PointField;
    constexpr int field_count = 9;
    fields.setPointCloud2Fields(
        field_count, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32, "z", 1, Field::FLOAT32,
        "direction", 1, Field::FLOAT32, "status", 1, Field::FLOAT32, "views", 1, Field::FLOAT32,
        "coverage", 1, Field::FLOAT32, "gain", 1, Field::FLOAT32, "no_return_mask", 1, Field::FLOAT32);
    const auto selected = [&](const Rating &row) { return !selection || row.status == *selection; };
    fields.resize(std::count_if(rows.begin(), rows.end(), selected));
    if (cloud.width) {
        sensor_msgs::PointCloud2Iterator<float> out(cloud, "x");
        enum Offset { X, Y, Z, Direction, StateCode, Views, Coverage, Gain, EmptyMask };
        for (const auto &row : rows) {
            if (!selected(row)) {
                continue;
            }
            const auto center = Surface{row.face.cell, row.face.direction, width_m}.center();
            out[X] = center.x();
            out[Y] = center.y();
            out[Z] = center.z();
            out[Direction] = row.face.direction;
            out[StateCode] = static_cast<int>(row.status);
            out[Views] = row.views;
            out[Coverage] = row.multi_coverage;
            out[Gain] = row.gain;
            out[EmptyMask] = row.evidence.empty_mask;
            ++out;
        }
    }
    publisher.publish(cloud);
}
} // namespace

struct BeamMonitor::Worker {
    Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
    double resolution;
    const Evaluator evaluator;
    FrontierSession session;
    ros::WallTimer completion_timer;
    bool allow_host_time;
    std::string frame_id;
    std::optional<uint32_t> sensor;
    ros::Publisher active, dormant, report;
    ros::Subscriber subscriber;
    std::mutex mutex;
    std::condition_variable wake;
    bool stop = false;
    std::deque<Version> versions;
    std::deque<Frame::ConstPtr> pending;
    std::thread worker;
    // 位姿与待匹配采样仅工作线程访问。已完成批次经互斥队列交给建图线程。
    std::deque<Pose> poses;
    std::deque<Frame::ConstPtr> frames;
    struct Completed {
        std_msgs::Header header;
        uint64_t revision = 0;
        Vec origin_m = Vec::Zero();
        std::vector<Rating> rows;
        /** @brief 验证完成队列中的批次身份和世界系原点。
         * @return 具有有效采样时间与原点时为真，允许没有几何面。
         */
        bool isValid() const {
            return !header.stamp.isZero() && !header.frame_id.empty() && origin_m.allFinite();
        }
    };
    std::deque<Completed> finished;
    struct Scene {
        std_msgs::Header header;
        Snapshot map;
        uint64_t revision = 0;
        /** @brief 检查几何采样时刻和分辨率。
         * @return 可用于时间匹配时为真。
         */
        bool isValid() const {
            return !header.stamp.isZero() && map.resolution() > 0;
        }
    };
    std::deque<Scene> scenes;
    uint64_t last_ns = 0;

    /** @brief 初始化单雷达话题与安装姿态，构造后启动消费者。
     * @param priv 私有句柄。
     * @param config 当前地图设置。
     * @param translation_m 雷达在机体系的位置（米）。
     * @param store 建图线程的观测存储，借用至工作线程退出后。
     * @param policy 已校验的多视点策略。
     */
    Worker(ros::NodeHandle &priv, const Config &config, Point translation_m, ViewStore &store,
           const Policy &policy)
        : resolution(config.resolution), evaluator(policy), session(store, policy, resolution),
          allow_host_time(priv.param("allow_host_beam_time", false)),
          frame_id(priv.param<std::string>("beam_frame", "livox_frame")) {
        std::vector<double> values;
        constexpr size_t matrix_entries = 9;
        if (!priv.getParam("lidar_rotation", values) || values.size() != matrix_entries) {
            throw std::invalid_argument("need row-major lidar_rotation");
        }
        mount.linear() = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(values.data());
        mount.translation() = Eigen::Map<const Vec>(translation_m.data());
        constexpr double rotation_tolerance = 1e-5;
        if (!mount.linear().isUnitary(rotation_tolerance) || mount.linear().determinant() <= 0 ||
            !mount.translation().allFinite()) {
            throw std::invalid_argument("invalid beam extrinsic");
        }
        mount.linear() = Eigen::Quaterniond(mount.linear()).normalized().toRotationMatrix();

        active = priv.advertise<Cloud>("frontier_active", 1);
        dormant = priv.advertise<Cloud>("frontier_dormant", 1);
        report = priv.advertise<Cloud>("frontier_assessment", 1);
        subscriber = priv.subscribe<Frame>(
            "beams", queue_depth, [this](const Frame::ConstPtr &frame) { enqueue(pending, frame); });
        // 正常飞行由每帧回调和定时器共同保证提交，悬停或停止时也不依赖新点云。
        constexpr double completion_period_s = 0.01;
        completion_timer = priv.createWallTimer(ros::WallDuration(completion_period_s),
                                                [this](const ros::WallTimerEvent &) { drain(); });
        worker = std::thread([this] { run(); });
    }
    /** @brief 停止接收，等待只读评价退出并在建图线程提交剩余结果。 */
    ~Worker() {
        completion_timer.stop();
        subscriber.shutdown();
        {
            std::lock_guard<std::mutex> lock(mutex);
            stop = true;
        }
        wake.notify_one();
        worker.join();
        drain();
    }

    /** @brief 仅由建图回调线程顺序提交后台测量，写入失败不发布未提交状态。 */
    void drain() {
        std::deque<Completed> batches;
        {
            std::lock_guard<std::mutex> lock(mutex);
            batches.swap(finished);
        }

        // 不持有队列锁访问 SQLite。异步晚到的过期面由会话逐面剔除。
        for (auto &batch : batches) {
            try {
                session.apply(batch.rows, batch.origin_m, batch.revision);
                publishRatings(active, batch.header, batch.rows, resolution, Status::Active);
                publishRatings(dormant, batch.header, batch.rows, resolution, Status::Dormant);
                publishRatings(report, batch.header, batch.rows, resolution, std::nullopt);
            } catch (const std::exception &error) {
                ROS_ERROR_STREAM("Frontier write failed: " << error.what());
            }
        }
    }

    /** @brief 只在队列临界区移动消息，不等待几何计算。
     * @param[in,out] queue 主线程与工作线程共享的输入队列。
     * @param sample 交给队列的快照或消息。
     */
    template <class T> void enqueue(std::deque<T> &queue, T sample) {
        std::lock_guard<std::mutex> lock(mutex);
        if (queue.size() >= queue_depth) {
            queue.pop_front();
        }
        queue.push_back(std::move(sample));
        wake.notify_one();
    }
    /** @brief 复制队列所有权，异步建索引。旁路异常不能阻断原有建图。 */
    void run() {
        for (;;) {
            std::deque<Version> maps;
            std::deque<Frame::ConstPtr> raw;
            {
                std::unique_lock<std::mutex> lock(mutex);
                wake.wait(lock, [this] { return stop || !pending.empty() || !versions.empty(); });
                if (stop && versions.empty() && pending.empty()) {
                    return;
                }
                maps.swap(versions);
                raw.swap(pending);
            }
            // 先按扫描顺序更新轨迹与地图，再消费能覆盖完整时段的球坐标批次。
            try {
                for (const auto &version : maps) {
                    Scene scene{version.header,
                                Snapshot(version.window, resolution, version.known, version.risks),
                                version.revision};
                    if (!scene.isValid()) {
                        continue;
                    }
                    poses.push_back(version.pose);
                    scenes.push_back(std::move(scene));
                    if (scenes.size() > queue_depth) {
                        scenes.pop_front();
                        poses.pop_front();
                    }
                }
                for (const auto &frame : raw) {
                    if (frames.size() >= queue_depth) {
                        frames.pop_front();
                    }
                    frames.push_back(frame);
                }
                while (!frames.empty() && !poses.empty() && process(*frames.front())) {
                    frames.pop_front();
                }
            } catch (const std::exception &error) {
                frames.clear();
                ROS_WARN_STREAM("Beam evaluation rejected: " << error.what());
            }
        }
    }
    /** @brief 按末束时间寻找最近的地图版本，插值使用真实起点和每束偏移。
     * @param frame 一批原始方向，借用至调用结束。
     * @return 已消费或拒绝时为真，尚需后续里程计时为假。
     */
    bool process(const Frame &frame) {
        const auto end = lastStamp(frame, allow_host_time);
        if (!end || frame.header.frame_id != frame_id || (sensor && frame.sensor_id != *sensor)) {
            ROS_WARN_THROTTLE(2., "Rejected beam quality, clock or frame");
            return true;
        }
        if (*end > poses.back().stamp_ns) {
            return *end - poses.back().stamp_ns > max_pose_interval_ns * queue_depth;
        }
        const auto difference = [&](const Pose &pose) {
            return std::max(*end, pose.stamp_ns) - std::min(*end, pose.stamp_ns);
        };
        auto match =
            std::min_element(poses.begin(), poses.end(), [&](const Pose &left, const Pose &right) {
                return difference(left) < difference(right);
            });
        if (match == poses.begin() || difference(*match) > end_tolerance_ns ||
            match->stamp_ns <= last_ns ||
            match->stamp_ns - std::prev(match)->stamp_ns > max_pose_interval_ns) {
            return true;
        }
        // 按每束的真实时刻变换射线，缺少插值支撑时拒绝。
        auto rays = registerScan(frame, poses, mount);
        if (!rays) {
            return true;
        }
        const auto index = size_t(match - poses.begin());
        const auto &after = scenes[index];
        const Vec origin = match->position_m + match->rotation * mount.translation();
        const AngularIndex angular(std::move(*rays), origin);
        // 后台只传递不可变来源的测量，尚未消费的结果不拥有数据库写权限。
        Completed batch{after.header, after.revision, origin,
                        evaluator.measure(scenes[index - 1].map, after.map, angular)};
        if (!batch.isValid()) {
            return true;
        }
        enqueue(finished, std::move(batch));
        sensor = frame.sensor_id;
        last_ns = match->stamp_ns;
        return true;
    }
};

BeamMonitor::BeamMonitor(ros::NodeHandle &priv, const Config &config, Point translation_m,
                         ViewStore &store)
    : worker_(std::make_unique<Worker>(priv, config, translation_m, store, readPolicy(priv, config))) {
}
BeamMonitor::~BeamMonitor() = default;
void BeamMonitor::submit(const Mapper &map, const Odom &odom) {
    const auto &position = odom.pose.pose.position;
    const auto &orientation = odom.pose.pose.orientation;
    Version version;
    version.header = odom.header;
    version.pose = {odom.header.stamp.toNSec(), Vec(position.x, position.y, position.z),
                    Eigen::Quaterniond(orientation.w, orientation.x, orientation.y, orientation.z)};
    // 在已提交的几何版本上清退滑出页，再合并已完成的测量。
    version.window = map.window();
    version.revision = worker_->session.move(version.window);
    worker_->drain();
    if (!version.isValid()) {
        return;
    }
    // 避免异步线程访问 SQLite 与滚动槽，按当前窗口复制已知段与命中风险。
    version.known = map.historyMap().known(version.window);
    if (const auto *observed = map.observations().frame()) {
        for (const auto &sample : observed->hits()) {
            version.risks.push_back(map.grid(sample.endpoint));
        }
    }
    worker_->enqueue(worker_->versions, std::move(version));
}
} // namespace mapping
