#pragma once
#include "map_manager/map_manager.hpp"
#include <Eigen/Geometry>
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/PointCloud2.h>
#include <cstring>

namespace mapping {
using Cloud=sensor_msgs::PointCloud2;
using Odom=nav_msgs::Odometry;
struct Scan {
    Point origin;
    std::vector<Point> points;
};
// The published XYZ values are already in world coordinates. Only rotate
// the IMU-to-lidar translation, not the points.
inline Scan decode(const Cloud& cloud,const Odom& odom,const std::string& frame,Point extrinsic) {
    if (cloud.header.stamp!=odom.header.stamp || cloud.header.frame_id!=frame ||
        odom.header.frame_id!=frame || frame.empty())
        throw std::invalid_argument("need equal stamps and common world frame");
    const auto& p=odom.pose.pose.position;
    const auto& q=odom.pose.pose.orientation;
    Eigen::Quaterniond R(q.w,q.x,q.y,q.z);
    if (!std::isfinite(R.norm()) || R.norm()<1e-8) throw std::invalid_argument("invalid attitude");
    Eigen::Vector3d o=Eigen::Vector3d(p.x,p.y,p.z)+R.normalized()*Eigen::Vector3d(extrinsic.data());
    if (!o.allFinite()) throw std::invalid_argument("invalid origin");
    if (cloud.is_bigendian || cloud.point_step<12 || cloud.row_step<size_t(cloud.width)*cloud.point_step ||
        cloud.data.size()<size_t(cloud.height)*cloud.row_step)
        throw std::invalid_argument("invalid or unsupported PointCloud2 layout");
    uint32_t offsets[3]{};
    for (int i=0;i<3;++i) {
        bool ok=false;
        for (const auto& f:cloud.fields) if (f.name==std::string(1,"xyz"[i]) &&
            f.datatype==sensor_msgs::PointField::FLOAT32 && f.count==1 && f.offset<=cloud.point_step-4) {
            offsets[i]=f.offset; ok=true; break;
        }
        if (!ok) throw std::invalid_argument("need float32 xyz");
    }
    Scan result{{o.x(),o.y(),o.z()},{}};
    result.points.reserve(size_t(cloud.height)*cloud.width);
    for (uint32_t row=0;row<cloud.height;++row)
    for (uint32_t col=0;col<cloud.width;++col) {
        auto ptr=cloud.data.data()+size_t(row)*cloud.row_step+size_t(col)*cloud.point_step;
        Point xyz;
        for (int i=0;i<3;++i) {
            float v;
            std::memcpy(&v,ptr+offsets[i],4);
            xyz[i]=v;
        }
        result.points.push_back(xyz);
    }
    return result;
}
} // namespace mapping
