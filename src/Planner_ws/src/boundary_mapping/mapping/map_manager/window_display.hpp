#pragma once
#include "cloud_callback.hpp"
#include <visualization_msgs/MarkerArray.h>

namespace mapping {
// 直接使用 Mapper 已提交帧的半开窗口和位姿，避免第二套滑窗判定。
class WindowDisplay {
    std::vector<geometry_msgs::Point> trail;
public:
    visualization_msgs::MarkerArray draw(const Odom& od, Point origin, Box box, double res,
                                          const FineMap* fine) {
        using M=visualization_msgs::Marker;
        visualization_msgs::MarkerArray msg;
        msg.markers.resize(3);
        // RViz 的 MarkerArray 允许在 Namespaces 下单独开关每一项。
        constexpr const char* layers[]={"window","vehicle","trail"};
        for (int i=0;i<3;++i) {
            auto& m=msg.markers[i];
            m.header=od.header;
            m.ns=layers[i];
            m.id=i;
            m.pose.orientation.w=1;
            m.color.a=1.f;
        }
        auto& frame=msg.markers[0];
        frame.type=M::LINE_LIST;
        frame.scale.x=0.045;
        frame.color.r=0.69; frame.color.g=0.55; frame.color.b=1;
        auto outline=[](M& marker,Box box,double res) {
            auto corner=[&](int k) {
                geometry_msgs::Point p;
                p.x=res*((k&1)?box.hi[0]:box.lo[0]);
                p.y=res*((k&2)?box.hi[1]:box.lo[1]);
                p.z=res*((k&4)?box.hi[2]:box.lo[2]);
                return p;
            };
            for (int k=0;k<8;++k) for (int bit:{1,2,4}) if (!(k&bit)) {
                marker.points.push_back(corner(k));
                marker.points.push_back(corner(k|bit));
            }
        };
        outline(frame,box,res);
        auto& vehicle=msg.markers[1];
        vehicle.type=M::ARROW;
        vehicle.pose.orientation=od.pose.pose.orientation;
        auto& p=vehicle.pose.position;
        p.x=origin[0]; p.y=origin[1]; p.z=origin[2];
        vehicle.scale.x=1.15; vehicle.scale.y=0.32; vehicle.scale.z=0.32;
        vehicle.color.r=1; vehicle.color.g=0.26; vehicle.color.b=0.25;
        if (trail.empty() || std::hypot(p.x-trail.back().x,p.y-trail.back().y,p.z-trail.back().z)>0.1) {
            if (trail.size()==2048) trail.erase(trail.begin());
            trail.push_back(p);
        }
        auto& line=msg.markers[2];
        line.type=M::LINE_STRIP;
        line.scale.x=0.07;
        line.color.r=1; line.color.g=0.4; line.color.b=0.52;
        line.points=trail;
        if (trail.size()==1) line.points.push_back(p);
        if (fine) {
            M detail=frame;
            detail.ns="fine_window";
            detail.color.r=0.32; detail.color.g=0.9; detail.color.b=0.97;
            detail.scale.x=0.025;
            detail.points.clear();
            outline(detail,fine->grid().window(),fine->resolution());
            msg.markers.push_back(std::move(detail));
        }
        return msg;
    }
};
} // namespace mapping
