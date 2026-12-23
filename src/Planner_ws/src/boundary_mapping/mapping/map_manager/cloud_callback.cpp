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
void publish(ros::Publisher& pub,const std_msgs::Header& header,
             const std::vector<Index>& cells,double resolution) {
    if (!pub.getNumSubscribers()) return;
    Cloud msg;
    msg.header=header;
    msg.height=1;
    sensor_msgs::PointCloud2Modifier mod(msg);
    mod.setPointCloud2FieldsByString(1,"xyz");
    mod.resize(cells.size());
    if (!cells.empty()) {
        sensor_msgs::PointCloud2Iterator<float> xyz(msg,"x");
        for (auto g:cells) {
            for (int i=0;i<3;++i) xyz[i]=(g[i]+0.5)*resolution;
            ++xyz;
        }
    }
    pub.publish(msg);
}
class Node {
    ros::NodeHandle nh, priv{"~"};
    message_filters::Subscriber<Cloud> cloud{nh,"cloud",8};
    message_filters::Subscriber<Odom> odom{nh,"odom",64};
    message_filters::TimeSynchronizer<Cloud,Odom> sync{cloud,odom,64};
    ros::Publisher occ=priv.advertise<Cloud>("occupied",1);
    ros::Publisher free=priv.advertise<Cloud>("free",1);
    ros::Publisher weak=priv.advertise<Cloud>("weak_occupied",1);
    ros::Publisher hit=priv.advertise<Cloud>("observed_hit",1);
    ros::Publisher clear=priv.advertise<Cloud>("observed_clear",1);
    ros::Publisher shadow=priv.advertise<Cloud>("observed_shadow",1);
    ros::Publisher fine_occ=priv.advertise<Cloud>("fine_occupied",1);
    ros::Publisher frontier=priv.advertise<Cloud>("frontier",1);
    ros::Publisher archive_occ=priv.advertise<Cloud>("history_occupied",1);
    ros::Publisher archive_free=priv.advertise<Cloud>("history_free",1);
    ros::Publisher archive_frontier=priv.advertise<Cloud>("history_frontier",1);
    ros::Publisher global_occ=priv.advertise<Cloud>("global_occupied",1);
    ros::Publisher window=priv.advertise<visualization_msgs::MarkerArray>("window",1);
    WindowDisplay display;
    std::unique_ptr<tf2_ros::TransformBroadcaster> forest_tf;
    ros::WallTime next_snapshot;
    std::unique_ptr<Mapper> map;
    std::unique_ptr<BeamMonitor> monitor;
    Point extrinsic{};
    std::string frame;
    ros::Time last;
    unsigned frames=0;
    void showObservations(const std_msgs::Header& h) {
        const auto* f=map->observations().frame();
        const bool show_hit=hit.getNumSubscribers(),show_clear=clear.getNumSubscribers();
        if (f && (show_hit || show_clear)) {
            std::vector<Index> ends,passes;
            f->forEachObserved([&](Index g,Evidence e) {
                if (show_hit && e.hit) ends.push_back(g);
                if (show_clear && e.clearVote()) passes.push_back(g);
            });
            publish(hit,h,ends,f->resolution());
            publish(clear,h,passes,f->resolution());
        }
        if (f && shadow.getNumSubscribers()) {
            std::vector<Index> blocked;
            f->forEachOccluded([&](Index g){ blocked.push_back(g); });
            publish(shadow,h,blocked,f->resolution());
        }
        if (auto fine=map->fineMap(); fine && fine_occ.getNumSubscribers()) {
            std::vector<Index> cells;
            auto b=fine->grid().window();
            for (int x=b.lo[0];x<b.hi[0];++x)
            for (int y=b.lo[1];y<b.hi[1];++y)
            for (int z=b.lo[2];z<b.hi[2];++z)
                if (fine->local({x,y,z})==State::Occupied) cells.push_back({x,y,z});
            publish(fine_occ,h,cells,fine->resolution());
        }
    }
    /** @brief 主线程融合严格同戳的世界点云与里程计，提交可选的只读观测版本。
     * @param c 非空世界系点云，共享所有权，时间为本次定位结束时刻。
     * @param o 非空世界系位姿，共享所有权，时间倒退或输入非法时忽略本帧。
     */
    void update(const Cloud::ConstPtr& c,const Odom::ConstPtr& o) {
        if (frames && c->header.stamp<=last) { ROS_WARN("Non-increasing scan time, skipping"); return; }
        Scan scan;
        try { scan=decode(*c,*o,frame,extrinsic); }
        catch (const std::invalid_argument& e) { ROS_ERROR_THROTTLE(1.0,"%s",e.what()); return; }
        auto s=map->integrate(scan.origin,scan.points,c->header.stamp.toNSec());
        // 原始方向没有写地图的入口。旁路只接收已完成的结果。
        if (monitor) {
            monitor->submit(*map, *o);
        }
        showObservations(c->header);
        // 森林演示使用同一对消息中的机体位姿，不影响上游定位发布的 TF。
        if (forest_tf) {
            geometry_msgs::TransformStamped tf;
            tf.header=o->header;
            tf.child_frame_id="forest_body";
            const auto& pose=o->pose.pose;
            tf.transform.translation.x=pose.position.x;
            tf.transform.translation.y=pose.position.y;
            tf.transform.translation.z=pose.position.z;
            tf.transform.rotation=pose.orientation;
            forest_tf->sendTransform(tf);
        }
        last=c->header.stamp;
        ++frames;
        ROS_INFO("frame=%u rays=%zu hits=%zu transitions=%zu changed=%zu shift=%d restored=%zu near_passes=%zu handoffs=%zu rays_ms=%.3f pass_cells=%zu fast_skips=%zu sort_ms=%.3f simd_packets=%zu block_runs=%zu",
                 frames,s.rays,s.hits,s.transitions,s.written.voxels,int(s.shifted),s.restored,
                 s.near_parent_passes,s.handoffs,s.ray_ms+s.fine_ray_ms,
                 s.pass_cells+s.fine_pass_cells,s.fast_skips+s.fine_fast_skips,s.sort_ms,
                 s.simd_packets,s.block_runs);
        auto box=map->window();
        double r=map->config().resolution;
        if (window.getNumSubscribers()) window.publish(display.draw(*o,scan.origin,box,r,map->fineMap()));
        if (global_occ.getNumSubscribers() && ros::WallTime::now()>=next_snapshot) {
            constexpr size_t limit=300000;
            auto cells=map->historyMap().occupiedSnapshot(limit+1);
            if (cells.size()>limit) {
                ROS_WARN_THROTTLE(10,"Global display limited to 300000 occupied cells");
                cells.resize(limit);
            }
            publish(global_occ,c->header,cells,r);
            next_snapshot=ros::WallTime::now()+ros::WallDuration(1.0);
        }
        const bool want_occ=occ.getNumSubscribers(),want_free=free.getNumSubscribers();
        const bool want_weak=weak.getNumSubscribers();
        if (want_occ || want_free || want_weak) {
            std::vector<Index> occupied_cells,free_cells,weak_cells;
            const auto& model=map->config().model;
            for (int x=box.lo[0];x<box.hi[0];++x)
            for (int y=box.lo[1];y<box.hi[1];++y)
            for (int z=box.lo[2];z<box.hi[2];++z) {
                Index g{x,y,z};
                const float odds=map->logOdds(g);
                const auto v=model.classify(odds);
                if (want_occ && v==State::Occupied) occupied_cells.push_back(g);
                if (want_free && v==State::Free) free_cells.push_back(g);
                // 只显示偏向占据的不确定格，包含占据退回不确定的情况。
                if (want_weak && v==State::Unknown && odds>0) weak_cells.push_back(g);
            }
            publish(occ,c->header,occupied_cells,r);
            publish(free,c->header,free_cells,r);
            publish(weak,c->header,weak_cells,r);
        }
        if (frontier.getNumSubscribers()) {
            publish(frontier,c->header,map->frontierCells(box),r);
        }
        // 显示范围限于窗口外一圈块，避免因订阅全局历史而扫描整库。
        for (int i=0;i<3;++i) { box.lo[i]-=N; box.hi[i]+=N; }
        const bool show_occ=archive_occ.getNumSubscribers(),show_free=archive_free.getNumSubscribers();
        if (show_occ || show_free) {
            std::vector<Index> occupied_cells,free_cells;
            for (auto run:map->historyMap().known(box)) {
                if (run.value==State::Occupied ? !show_occ : !show_free) continue;
                auto& cells=run.value==State::Occupied ? occupied_cells : free_cells;
                for (Index g=run.begin;g[2]<run.end_z;++g[2]) cells.push_back(g);
            }
            publish(archive_occ,c->header,occupied_cells,r);
            publish(archive_free,c->header,free_cells,r);
        }
        if (archive_frontier.getNumSubscribers())
            publish(archive_frontier,c->header,map->frontierCells(box),r);
    }
public:
    /** @brief 在 ROS 主线程解析参数，建立地图及同时间戳回调。
     * @details 雷达外参平移为米。非法配置抛异常；向量指令不可用时提示回退。
     */
    Node() {
        // 显式选择射线调度，保持未开启双层的行为。

        std::string path, id;
        std::vector<double> translation_m;
        Config cfg;
        int depth = priv.param("observation_frames", 4);
        if (depth < 0 || depth > 8) {
            throw std::invalid_argument("observation_frames must be 0..8");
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
        if (priv.param("publish_forest_tf", false)) {
            forest_tf = std::make_unique<tf2_ros::TransformBroadcaster>();
        }
        priv.param<std::string>("frame", frame, "world");
        priv.param("resolution", cfg.resolution, cfg.resolution);
        priv.param("range", cfg.range, cfg.range);
        priv.param("blind", cfg.blind, cfg.blind);
        int cache_blocks = 256;
        priv.param("cache_blocks", cache_blocks, cache_blocks);
        if (cache_blocks < 0) {
            throw std::invalid_argument("negative cache size");
        }
        cfg.cache_blocks = size_t(cache_blocks);
        if (!priv.getParam("database", path) || path.empty() || !priv.getParam("map_id", id) ||
            id.empty() || !priv.getParam("lidar_translation", translation_m) ||
            translation_m.size() != 3) {
            throw std::invalid_argument("need database, map_id and lidar_translation[3]");
        }
        std::copy(translation_m.begin(), translation_m.end(), extrinsic.begin());
        map = std::make_unique<Mapper>(cfg, path, id + "/" + frame);
        if (priv.param("beam_observation", false)) {
            monitor = std::make_unique<BeamMonitor>(priv, cfg, extrinsic);
        }
        sync.registerCallback(
            boost::bind(&Node::update, this, boost::placeholders::_1, boost::placeholders::_2));
        ROS_INFO("Waiting for exact cloud/odom pairs in %s", frame.c_str());
    }
};
} // namespace mapping
int main(int argc, char **argv) {
    ros::init(argc,argv,"boundary_mapping");
    try { mapping::Node node; ros::spin(); }
    catch (const std::exception& e) { ROS_FATAL("%s",e.what()); return 1; }
}
