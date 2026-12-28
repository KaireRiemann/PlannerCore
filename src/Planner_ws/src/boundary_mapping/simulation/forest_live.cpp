// 手动运动学仿真。MARSIM 使用当前位姿渲染世界系扫描，场景点不进入建图节点。
#include <marsim_render/marsim_render.hpp>
#include <ros/ros.h>
#include "beam_scene.hpp"
#include "ideal_vehicle.hpp"
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <algorithm>
#include <cmath>
#include <yaml-cpp/yaml.h>

namespace {
class Vehicle {
    Eigen::Vector3d position{0.,0.,2.};
    double yaw=0;
    geometry_msgs::Twist command;
    ros::WallTime last_command;
public:
    void control(const geometry_msgs::Twist::ConstPtr& msg) {
        command={};
        const auto& v=msg->linear;
        if (!std::isfinite(v.x) || !std::isfinite(v.y) ||
            !std::isfinite(v.z) || !std::isfinite(msg->angular.z)) return;
        double scale=std::max(1.,std::hypot(v.x,v.y)/4.);
        command.linear.x=v.x/scale;
        command.linear.y=v.y/scale;
        command.linear.z=std::clamp(v.z,-2.,2.);
        command.angular.z=std::clamp(msg->angular.z,-2.,2.);
        last_command=ros::WallTime::now();
    }

    // 机头为 +X，左为 +Y。失去控制输入 0.3 秒后悬停。
    nav_msgs::Odometry step(ros::WallTime now,double dt) {
        if ((now-last_command).toSec()>0.3) command={};
        double mid=yaw+0.5*command.angular.z*dt;
        Eigen::AngleAxisd rotation(mid,Eigen::Vector3d::UnitZ());
        const auto& v=command.linear;
        Eigen::Vector3d next=position+dt*(rotation*Eigen::Vector3d(v.x,v.y,v.z));
        // 限制在森林场景范围内，未做树木碰撞检测。
        next=next.cwiseMax(Eigen::Vector3d(-28,-17,0.4)).cwiseMin(Eigen::Vector3d(50,6,14));
        Eigen::Vector3d actual=rotation.inverse()*((next-position)/dt);
        position=next;
        yaw=std::remainder(yaw+command.angular.z*dt,2*M_PI);
        nav_msgs::Odometry od;
        od.header.frame_id="world";
        od.header.stamp=ros::Time::now();
        od.child_frame_id="forest_body";
        auto& p=od.pose.pose;
        p.position.x=position.x(); p.position.y=position.y(); p.position.z=position.z();
        p.orientation.w=std::cos(yaw/2); p.orientation.z=std::sin(yaw/2);
        od.twist.twist.linear.x=actual.x(); od.twist.twist.linear.y=actual.y();
        od.twist.twist.linear.z=actual.z(); od.twist.twist.angular.z=command.angular.z;
        return od;
    }
};

/** @brief 输出世界端点和可选的球坐标批次，禁止将渲染器的无穷远标记提交为回波。
 * @param[in,out] sensor 带 OpenGL 上下文的渲染器，限主线程。
 * @param od 当前采样的世界系姿态。
 * @param time_s 扫描图案起点（秒）。
 * @param range_m 与渲染器配置一致的回波上限（米）。
 * @param scenario 可选实验帧号，普通森林飞行为空。
 * @param[in,out] beams 旁路发布器，默认未启用。
 * @return 当前时刻真实有效的 XYZ 点云，允许为空。
 */
sensor_msgs::PointCloud2 scan(marsim::MarsimRender &sensor, const nav_msgs::Odometry &od, double time_s, double range_m,
                              std::optional<unsigned> scenario, ros::Publisher &beams) {
    using namespace beam_scene;
    const auto &position = od.pose.pose.position;
    const auto &orientation = od.pose.pose.orientation;
    const Vec origin(position.x, position.y, position.z);
    const Eigen::Quaterniond rotation(orientation.w, 0, 0, orientation.z);
    std::vector<Vec> echoes;
    Frame frame;
    frame.header = od.header;
    frame.sequence = od.header.stamp.toNSec();
    frame.header.frame_id = "forest_body";
    frame.packet_count = 1;
    frame.clock_synced = true;

    // 仿真器按单时刻渲染。初始地板扫描仅供专项回归构造自由与未知的边界。
    if (scenario && *scenario < prior_frames) {
        seed(origin, frame, echoes);
    } else {
        pcl::PointCloud<pcl::PointXYZI>::Ptr points(new pcl::PointCloud<pcl::PointXYZI>);
        Vec renderer_origin = origin;
        if (scenario) {
            renderer_origin.z() += renderer_height_offset_m;
        }
        sensor.renderOnceInWorld(renderer_origin.cast<float>(), rotation.cast<float>(), time_s, points);
        echoes.reserve(points->size());
        if (beams) {
            frame.beams.reserve(points->size());
        }
        for (const auto &point : *points) {
            const Vec world(point.x, point.y, point.z);
            const Vec delta = world - renderer_origin;
            const double distance = delta.norm();
            if (!std::isfinite(distance) || distance <= 0) {
                continue;
            }
            const Vec unit = delta / distance;
            std::optional<double> depth;
            if (distance <= range_m) {
                depth = distance;
            }
            if (scenario) {
                depth = panel(*scenario, origin, unit, depth);
            }
            if (beams) {
                append(frame, rotation.inverse() * unit, depth);
            }
            if (depth) {
                if (scenario) {
                    echoes.push_back(origin + *depth * unit);
                } else {
                    echoes.push_back(world);
                }
            }
        }
    }

    // 用相同时间戳分流。无回波只出现在 beams 话题。
    if (beams) {
        beams.publish(frame);
    }
    sensor_msgs::PointCloud2 result;
    result.header = od.header;
    result.height = 1;
    sensor_msgs::PointCloud2Modifier fields(result);
    fields.setPointCloud2FieldsByString(1, "xyz");
    fields.resize(echoes.size());
    if (echoes.empty()) {
        return result;
    }
    sensor_msgs::PointCloud2Iterator<float> xyz(result, "x");
    constexpr int X = 0, Y = 1, Z = 2;
    for (const auto &hit : echoes) {
        xyz[X] = hit.x();
        xyz[Y] = hit.y();
        xyz[Z] = hit.z();
        ++xyz;
    }
    return result;
}
} // namespace

/** @brief 运行交互森林或定长无回波实验，单主线程渲染。
 * @param argc 启动参数数量。
 * @param argv 调用方持有的 ROS 命令行，进程生命周期内有效。
 * @return 正常停止返回零，初始化或渲染失败返回一。
 */
int main(int argc, char **argv) try {
    ros::init(argc, argv, "forest_sim");
    ros::NodeHandle nh("~");
    int lidar = nh.param("lidar", 3);
    if (lidar != 2 && lidar != 3) {
        throw std::invalid_argument("lidar must be 2 or 3");
    }
    Vehicle vehicle;
    const bool tracking = nh.param("ideal_tracking", false);
    forest_simulation::IdealVehicle ideal(nh, tracking);
    ros::Subscriber cmd;
    if (!tracking) {
        cmd = nh.subscribe("cmd_vel", 1, &Vehicle::control, &vehicle);
    }
    auto odom = nh.advertise<nav_msgs::Odometry>("odom", 2);
    auto cloud = nh.advertise<sensor_msgs::PointCloud2>("cloud", 2);
    const bool demo = nh.param("beam_demo", false);
    const bool publish_beams = nh.param("publish_beams", false);
    if (demo && (tracking || !publish_beams)) {
        throw std::invalid_argument("demo requires beams and exclusive pose control");
    }
    ros::Publisher beams;
    if (publish_beams) {
        beams = nh.advertise<beam_scene::Frame>("beams", 4);
    }
    if (!std::getenv("DISPLAY")) {
        throw std::runtime_error("MARSIM needs DISPLAY or xvfb-run");
    }
    const std::string prefix = publish_beams ? "beams_" : "forest_";
    // 由同一份传感器配置决定渲染和回波截断，保留原专项实验的量程。
    const bool long_range = nh.param("long_range", false);
    if (long_range && (publish_beams || lidar != 2)) {
        throw std::invalid_argument("long range requires the 360 degree cloud sensor");
    }
    const std::string profile = long_range ? "long_range_" : prefix;
    const auto path = std::string(SCENE_DIR) + profile + std::to_string(lidar) + ".yaml";
    const double range_m = YAML::LoadFile(path)["sensing_horizon"].as<double>();
    if (!(range_m > 0 && std::isfinite(range_m))) {
        throw std::invalid_argument("invalid sensing horizon");
    }
    marsim::MarsimRender sensor(path);
    if (!glfwGetCurrentContext() || !glGetString(GL_RENDERER)) {
        throw std::runtime_error("MARSIM could not initialize OpenGL");
    }
    ROS_INFO_STREAM("MARSIM forest.pcd, renderer " << glGetString(GL_RENDERER));
    ros::WallRate rate(10);
    auto start = ros::WallTime::now(), prev = start;
    unsigned index = 0;
    while (ros::ok()) {
        // 实验首帧需等待订阅建立。结束后保留进程供 RViz 查看。
        if (demo && (index >= beam_scene::end_frame || !beams.getNumSubscribers() ||
                     !odom.getNumSubscribers() || !cloud.getNumSubscribers())) {
            rate.sleep();
            continue;
        }
        ros::spinOnce();
        auto now = ros::WallTime::now();
        // 手控和理想轨迹执行互斥，渲染和里程计共享同一次采样。
        const double dt_s = std::clamp((now - prev).toSec(), 1e-6, 0.2);
        auto od = tracking ? ideal.observe() : vehicle.step(now, dt_s);
        prev = now;
        std::optional<unsigned> scenario;
        double time_s = (now - start).toSec();
        if (demo) {
            scenario = index;
            od = beam_scene::pose(index);
            constexpr double period_s = 0.1;
            time_s = index * period_s;
            ++index;
        }
        auto points = scan(sensor, od, time_s, range_m, scenario, beams);
        odom.publish(od);
        cloud.publish(points);
        rate.sleep();
    }
    return 0;
} catch (const std::exception &e) {
    ROS_FATAL("%s", e.what());
    return 1;
}
