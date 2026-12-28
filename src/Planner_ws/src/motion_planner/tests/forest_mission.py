#!/usr/bin/env python3
"""同一张滚动地图连续下发多个目标，不重启节点。"""

import json
import time
from queue import Queue

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from motion_planner.msg import NavigationStatus
from nav_msgs.msg import Odometry

from click_forest import SETTLE_S, TIMEOUT_S, WORLD, clearance, load_scene, xyz

GOALS_M = [(14.0, 0.0, 2.0), (16.0, 0.0, 2.3), (17.0, 0.0, 2.0), (13.0, -5.0, 2.0)]
POSITION_M = 0.15
SPEED_M_S = 0.10


def visit(publisher, reports, samples, generation, target_m):
    """@brief 发布一次三维目标并独立检查反馈驻留。
    @param publisher 已连接的 ROS 世界系目标发布者。
    @param reports 按接收顺序缓存的状态消息。
    @param samples 同一仿真器的里程计队列。
    @param generation 该目标期望的任务代次。
    @param target_m 世界系目的地，米。
    @return 实际里程计折线和已确认到达的状态，失效或超时抛异常。
    """
    message = PoseStamped()
    message.header.frame_id = WORLD
    message.header.stamp = rospy.Time.now()
    message.pose.position.x, message.pose.position.y, message.pose.position.z = target_m
    message.pose.orientation.w = 1.0
    publisher.publish(message)

    # 上一段的 ARRIVED 不能结束本段。队列中仅消费目标发出后的里程计。
    positions = []
    inside_s = None
    latest = None
    deadline = time.monotonic() + TIMEOUT_S
    while time.monotonic() < deadline:
        sample = samples.get(timeout=TIMEOUT_S)
        if sample.header.stamp < message.header.stamp:
            continue
        positions.append(xyz(sample.pose.pose.position))
        stamp_s = sample.header.stamp.to_sec()
        near = np.linalg.norm(positions[-1] - target_m) <= POSITION_M
        stopped = np.linalg.norm(xyz(sample.twist.twist.linear)) <= SPEED_M_S
        if near and stopped:
            if inside_s is None:
                inside_s = stamp_s
        else:
            inside_s = None
        while not reports.empty():
            latest = reports.get_nowait()
            if latest.phase == "FAULT" or latest.revoked or latest.generation > generation:
                raise RuntimeError(str(latest))
        settled = inside_s is not None and stamp_s - inside_s >= SETTLE_S
        if settled and latest and latest.generation == generation and latest.phase == "ARRIVED":
            return positions, latest
    raise RuntimeError(f"mission timeout at goal {generation}, {latest}")


def run():
    """@brief 在未接收过目标的会话中依次飞往四个目的地。
    @return 各段累计状态及独立森林点云净空下界，失败抛异常。
    """
    scene = load_scene()
    reports = Queue()
    samples = Queue()
    rospy.Subscriber("/planner/navigation", NavigationStatus, reports.put)
    rospy.Subscriber("/Odometry", Odometry, samples.put)
    publisher = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
    deadline = time.monotonic() + TIMEOUT_S
    while time.monotonic() < deadline:
        status = reports.get(timeout=TIMEOUT_S)
        if status.generation:
            raise RuntimeError("use a fresh simulation")
        if status.phase == "WAIT_GOAL" and publisher.get_num_connections():
            break
    else:
        raise RuntimeError("no idle map")

    # 每一段都检查独立真值，保留跨目标不清零的接续计数。
    extent_m = rospy.get_param("/planner/half_extent_m")
    results = []
    for generation, target_m in enumerate(GOALS_M, start=1):
        positions, status = visit(publisher, reports, samples, generation, target_m)
        distance_m = clearance(scene, positions)
        if distance_m <= extent_m or status.max_join_error > 1e-7:
            raise RuntimeError(f"clearance or continuity failed at goal {generation}")
        results.append(dict(goal_m=target_m, generation=status.generation, sequence=status.sequence,
                            min_clearance_lower_m=distance_m, replans=status.replans,
                            replacements=status.replacements, brakes=status.brakes, revoked=status.revoked,
                            joins=status.joins, max_join_error=status.max_join_error))
    return results


if __name__ == "__main__":
    rospy.init_node("forest_mission_check")
    print(json.dumps(run(), allow_nan=False))
