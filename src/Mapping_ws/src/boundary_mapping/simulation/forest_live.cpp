// 手动运动学仿真。MARSIM 使用当前位姿渲染世界系扫描，场景点不进入建图节点。
#include <marsim_render/marsim_render.hpp>
#include <ros/ros.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <algorithm>
#include <cmath>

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

sensor_msgs::PointCloud2 scan(marsim::MarsimRender& sensor,const nav_msgs::Odometry& od,double time_s) {
    auto& p=od.pose.pose.position;
    auto& q=od.pose.pose.orientation;
    pcl::PointCloud<pcl::PointXYZI>::Ptr points(new pcl::PointCloud<pcl::PointXYZI>);
    sensor.renderOnceInWorld(Eigen::Vector3f(p.x,p.y,p.z),Eigen::Quaternionf(q.w,0,0,q.z),time_s,points);
    sensor_msgs::PointCloud2 result;
    result.header=od.header;
    result.height=1;
    sensor_msgs::PointCloud2Modifier fields(result);
    fields.setPointCloud2FieldsByString(1,"xyz");
    fields.resize(points->size());
    if (!points->empty()) {
        sensor_msgs::PointCloud2Iterator<float> xyz(result,"x");
        for (const auto& point:*points) {
            xyz[0]=point.x; xyz[1]=point.y; xyz[2]=point.z;
            ++xyz;
        }
    }
    return result;
}
} // namespace

int main(int argc,char** argv) try {
    ros::init(argc,argv,"forest_sim");
    ros::NodeHandle nh("~");
    int lidar=nh.param("lidar",3);
    if (lidar!=2 && lidar!=3) throw std::invalid_argument("lidar must be 2 or 3");
    Vehicle vehicle;
    auto cmd=nh.subscribe("cmd_vel",1,&Vehicle::control,&vehicle);
    auto odom=nh.advertise<nav_msgs::Odometry>("odom",2);
    auto cloud=nh.advertise<sensor_msgs::PointCloud2>("cloud",2);
    if (!std::getenv("DISPLAY")) throw std::runtime_error("MARSIM needs DISPLAY or xvfb-run");
    marsim::MarsimRender sensor(std::string(SCENE_DIR)+"forest_"+std::to_string(lidar)+".yaml");
    if (!glfwGetCurrentContext() || !glGetString(GL_RENDERER))
        throw std::runtime_error("MARSIM could not initialize OpenGL");
    ROS_INFO_STREAM("MARSIM forest.pcd, renderer " << glGetString(GL_RENDERER));
    ros::WallRate rate(10);
    auto start=ros::WallTime::now(),prev=start;
    while (ros::ok()) {
        ros::spinOnce();
        auto now=ros::WallTime::now();
        auto od=vehicle.step(now,std::clamp((now-prev).toSec(),1e-6,0.2));
        prev=now;
        auto points=scan(sensor,od,(now-start).toSec());
        odom.publish(od);
        cloud.publish(points);
        rate.sleep();
    }
    return 0;
} catch (const std::exception& e) { ROS_FATAL("%s",e.what()); return 1; }
