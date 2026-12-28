#include "io/ros1/flight_scene.hpp"
#include <iomanip>
#include <Eigen/Geometry>
#include <sstream>

namespace motion_planner::navigation {
namespace {
using Marker = visualization_msgs::Marker;
using Scene = visualization_msgs::MarkerArray;

/** @brief 生成世界坐标点。
 * @param position 世界系三轴数值，单位米。
 * @return 复制后的点消息。
 */
geometry_msgs::Point world(const Position &position) {
    geometry_msgs::Point result;
    result.x = position.x();
    result.y = position.y();
    result.z = position.z();
    return result;
}

/** @brief 添加一个带唯一序号的可视元素。
 * @param[in,out] scene 当前帧消息，首项为清理命令。
 * @param label 显示分组名。
 * @param type RViz 图元类型。
 * @param rgb 以十六进制 RRGGBB 表示的颜色。
 * @param size_m 点直径、线宽或文字高度，米。
 * @return 当前元素的可写借用，下一次添加前有效。
 */
Marker &add(Scene &scene, const std::string &label, int type, unsigned rgb, double size_m) {
    auto &marker = scene.markers.emplace_back();
    marker.header = scene.markers.front().header;
    marker.ns = label;
    marker.id = static_cast<int>(scene.markers.size());
    marker.type = type;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = size_m;
    marker.scale.y = size_m;
    marker.scale.z = size_m;
    marker.color.r = ((rgb >> 16) & 255) / 255.0;
    marker.color.g = ((rgb >> 8) & 255) / 255.0;
    marker.color.b = (rgb & 255) / 255.0;
    marker.color.a = 1.0;
    return marker;
}

/** @brief 两平面相交成直线，其余平面裁剪出真实凸域棱边，平行或退化时跳过。
 * @param region 世界系安全域（米），仅用于显示。
 * @param[in,out] wire 当前帧线段列表，不持有地图引用。
 */
void drawRegion(const Polytope &region, Marker &wire) {
    auto planes = region.cuts;
    for (int axis = 0; axis < Position::RowsAtCompileTime; ++axis) {
        planes.push_back({Position::Unit(axis), region.bounds.upper_m(axis)});
        planes.push_back({-Position::Unit(axis), -region.bounds.lower_m(axis)});
    }

    // 以两法向张成的平面内最近点作参数原点。
    constexpr double tolerance = 1e-8;
    for (auto first = planes.begin(); first != planes.end(); ++first) {
        for (auto next = first + 1; next != planes.end(); ++next) {
            const Position direction = first->normal.cross(next->normal);
            if (direction.squaredNorm() < tolerance) {
                continue;
            }
            const Position origin = (first->limit_m * next->normal - next->limit_m * first->normal)
                .cross(direction) / direction.squaredNorm();
            double begin = -std::numeric_limits<double>::infinity();
            double end = -begin;
            for (const auto &plane : planes) {
                const double slope = direction.dot(plane.normal);
                const double gap = plane.limit_m - origin.dot(plane.normal);
                if (std::abs(slope) <= tolerance && gap < -tolerance) {
                    end = begin;
                    break;
                }
                if (slope > tolerance) {
                    end = std::min(end, gap / slope);
                } else if (slope < -tolerance) {
                    begin = std::max(begin, gap / slope);
                }
            }
            if (std::isfinite(end - begin) && end - begin > tolerance) {
                wire.points.push_back(world(origin + begin * direction));
                wire.points.push_back(world(origin + end * direction));
            }
        }
    }
}

/** @brief 用折线显示测量轨迹或搜索引导。
 * @param[in,out] scene 当前帧标记。
 * @param path 世界系点序列（米）。
 * @param label RViz 图层名。
 * @param rgb 线条颜色。
 * @param width_m 线宽（米）。
 */
void line(Scene &scene, const Path &path, const std::string &label, unsigned rgb, double width_m) {
    if (path.size() < 2) {
        return;
    }
    auto &marker = add(scene, label, Marker::LINE_STRIP, rgb, width_m);
    for (const auto &position : path) {
        marker.points.push_back(world(position));
    }
}

/** @brief 显示从当前时刻起的剩余多项式及终点。
 * @param[in,out] scene 当前帧标记。
 * @param flight 只读计划，可为空。
 * @param scheduled 是否为尚未生效的后继轨迹。
 * @param message 同帧安全区间，失效的旧轨远端不再显示为可执行。
 * @param now_s 当前绝对 ROS 秒。
 */
void curve(Scene &scene, const Plan &flight, bool scheduled, const NavigationStatus &message, double now_s) {
    if (!flight) {
        return;
    }
    const double first_s = std::max(now_s, flight->start_s);
    double end_s = flight->start_s + flight->ends_s.back();
    if (!scheduled && message.has_hazard) {
        end_s = std::min(end_s, now_s + message.prefix_s);
    }
    constexpr int samples = 64;
    Path points;
    for (int row = 0; row <= samples; ++row) {
        const double stamp_s = first_s + (end_s - first_s) * row / samples;
        points.push_back(flight->evaluate(stamp_s).col(Location));
    }
    const unsigned color = flight->braking ? 0xff624c : 0x24ffc0;
    if (scheduled && flight->braking) {
        line(scene, points, "Reserve", 0xffb740, 0.065);
    } else {
        line(scene, points, scheduled ? "Pending" : "NUBS", scheduled ? 0xc28bff : color, 0.095);
    }
    if (!scheduled && !flight->route.final) {
        add(scene, "Local stop", Marker::SPHERE, 0xff9b44, 0.28).pose.position = world(points.back());
    }
}
}  // namespace

Scene drawFlight(const Status &status, const NavigationStatus &message, const Path &trail) {
    Scene scene;
    auto &reset = scene.markers.emplace_back();
    reset.header = message.header;
    reset.action = Marker::DELETEALL;

    // 走廊表示已含机体净空的参考点可行域。
    if (const auto &active = status.executing; active && !active->braking) {
        auto &wire = add(scene, "Safe corridor", Marker::LINE_LIST, 0x389eff, 0.012);
        for (const auto &region : active->route.regions) {
            drawRegion(region, wire);
        }
        line(scene, active->route.raw_m, "Search", 0xa2afc0, 0.025);
        line(scene, active->route.guide_m, "Guide", 0x36c9fd, 0.045);
    }
    curve(scene, status.executing, false, message, message.header.stamp.toSec());
    curve(scene, status.scheduled, true, message, message.header.stamp.toSec());
    if (status.backup && !status.scheduled) {
        curve(scene, status.backup, true, message, message.header.stamp.toSec());
    }
    line(scene, trail, "Odometry", 0xf2f7ff, 0.065);
    if (status.goal_m) {
        add(scene, "Goal", Marker::SPHERE, 0xff4767, 0.36).pose.position = message.goal;
    }

    // 状态文字跟随最新反馈，不能用理想参考冒充实测位置。
    if (!trail.empty()) {
        add(scene, "Vehicle", Marker::SPHERE, 0x329dff, 0.32).pose.position = world(trail.back());
        auto &text = add(scene, "Navigation", Marker::TEXT_VIEW_FACING, 0xffffff, 0.28);
        text.pose.position = world(trail.back() + Position(0, 0, 1.6));
        std::ostringstream line_text;
        line_text << message.phase << "   #" << status.sequence;
        if (message.channel_id > 0) {
            line_text << "   C" << message.channel_id << "   switches " << message.channel_switches;
        }
        if (status.goal_m) {
            line_text << "   " << std::fixed << std::setprecision(1)
                      << (*status.goal_m - trail.back()).norm() << " m";
        }
        text.text = line_text.str();
    }
    return scene;
}

Scene drawChannels(const Status &status, const NavigationStatus &message, bool corridors) {
    Scene scene;
    auto &reset = scene.markers.emplace_back();
    reset.header = message.header;
    reset.action = Marker::DELETEALL;
    if (status.channels.empty()) {
        return scene;
    }

    // 颜色对应池内顺序，星号仅标记后端推荐。已提交的持久通道编号在机体上方。
    constexpr unsigned blue = 0x60adff;
    constexpr unsigned amber = 0xffac44;
    constexpr unsigned violet = 0xe984ff;
    constexpr double label_step_m = 0.32;
    std::size_t slot = 0;
    for (const auto &view : status.channels) {
        if (!view.isValid()) {
            continue;
        }
        unsigned color = violet;
        if (slot == 0) {
            color = blue;
        } else if (slot == 1) {
            color = amber;
        }
        ++slot;
        if (corridors) {
            if (view.regions.empty()) {
                continue;
            }
            auto &wire = add(scene, "Branch CIRI", Marker::LINE_LIST, color, 0.012);
            for (const auto &region : view.regions) {
                drawRegion(region, wire);
            }
            continue;
        }

        // 仅通过认证的曲线显示粗线和物理代价。错开同一目标的多个标签。
        line(scene, view.guide_m, "Branch guides", color, 0.025);
        line(scene, view.curve_m, "Branch NUBS", color, 0.055);
        add(scene, "Relays", Marker::SPHERE, color, 0.18).pose.position = world(view.guide_m.back());
        auto &label = add(scene, "Branch scores", Marker::TEXT_VIEW_FACING, color, 0.22);
        label.pose.position = world(view.guide_m.back() + Position::UnitZ() * (label_step_m * slot));
        std::ostringstream text;
        text << (view.selected ? "* " : "") << "B" << slot;
        if (view.cost_s) {
            text << (view.switches ? " switch" : "") << " J=" << std::fixed << std::setprecision(2)
                 << *view.cost_s << " s";
        } else {
            text << (view.regions.empty() ? " guide" : " no certificate");
        }
        label.text = text.str();
    }
    if (!corridors) {
        auto &joint = add(scene, "Handoff", Marker::SPHERE, 0xffea78, 0.23);
        joint.pose.position = world(status.channels.front().guide_m.front());
    }
    return scene;
}

}  // namespace motion_planner::navigation
