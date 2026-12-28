#!/usr/bin/env python3
"""独立静态森林验收。只发布一次目标，真值点云仅读入测试进程。"""

import argparse
import json
import time
from pathlib import Path
from queue import Queue

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from scipy.spatial import cKDTree
from motion_planner.msg import NavigationStatus, PlanningCycle

WORLD = "world"
SPACING_M = 0.02
AXES = 3
CHANNELS = AXES + 1
TIMEOUT_S = 45.0
SETTLE_S = 0.5


def load_scene():
    """@brief 按固定森林二进制布局读取真值，无任何发布接口。
    @return 用于检查世界系折线扫掠的独立 KD 树，格式不符抛异常。
    """
    source = Path(__file__).resolve().parents[2] / "boundary_mapping/simulation/pcd/forest.pcd"
    with source.open("rb") as stream:
        while True:
            field = stream.readline()
            if field == b"DATA binary\n":
                break
            if not field or field.startswith(b"DATA"):
                raise ValueError("expected binary forest")
        points = np.fromfile(stream, dtype="<f4").reshape(-1, CHANNELS)
    return cKDTree(points[:, :AXES])


def clearance(scene, positions):
    """@brief 用无穷范数检查连续折线与真值点的距离下界，包络与 Mapping 保持一致。
    @param scene 仅读取的森林真值树。
    @param positions 按时间升序的世界位置（米）。
    @return 插值间距引起的半步误差扣除后的保守距离（米）。
    """
    samples = []
    for start, end in zip(positions, positions[1:]):
        count = max(1, int(np.ceil(np.linalg.norm(end - start) / SPACING_M)))
        samples.append(np.linspace(start, end, count + 1))
    distances, _ = scene.query(np.vstack(samples), p=np.inf)
    return float(np.min(distances) - SPACING_M / 2)


def xyz(value):
    """@brief 将 ROS 位置或速度向量转为数组。
    @param value 同一坐标系内的三维向量。
    @return 独立三轴数组。
    """
    return np.array([value.x, value.y, value.z])


def run(goal, spatial):
    """@brief 检查单击任务的实际到达、绕障及运动接续，须在新建的独立 master 上运行。
    @param goal 世界系三维目标（米）。
    @param spatial 是否使用三维目标通道。
    @return 独立测得的任务记录，不达标或超时抛出异常。
    """
    scene = load_scene()
    samples = Queue()
    reports = Queue()
    cycles = Queue()
    commands = Queue()
    rospy.Subscriber("/planner/cycles", PlanningCycle, cycles.put)
    rospy.Subscriber("/planner/sim_reference", Odometry, commands.put)
    rospy.Subscriber("/Odometry", Odometry, samples.put)
    rospy.Subscriber("/planner/navigation", NavigationStatus, reports.put)
    topic = "/move_base_simple/goal" if spatial else "/planner/click"
    publisher = rospy.Publisher(topic, PoseStamped, queue_size=1)
    deadline = time.monotonic() + TIMEOUT_S
    while time.monotonic() < deadline:
        initial = reports.get(timeout=TIMEOUT_S)
        if initial.phase == "WAIT_GOAL" and initial.map_revision >= 5 and publisher.get_num_connections():
            break
    else:
        raise RuntimeError("no idle map")

    # 输入与 RViz 相同。启动时必须为没有别的轨迹或自动目标的新会话。
    if initial.sequence or initial.generation:
        raise RuntimeError("use a fresh simulation")
    message = PoseStamped()
    message.header.frame_id = WORLD
    message.header.stamp = rospy.Time.now()
    message.pose.position.x, message.pose.position.y, message.pose.position.z = goal
    message.pose.orientation.w = 1.0
    publisher.publish(message)

    positions = []
    speeds = []
    inside_s = None
    status = initial
    arrived = False
    while time.monotonic() < deadline:
        odom = samples.get(timeout=TIMEOUT_S)
        if odom.header.stamp < message.header.stamp:
            continue
        stamp_s = odom.header.stamp.to_sec()
        positions.append(xyz(odom.pose.pose.position))
        speeds.append(np.linalg.norm(xyz(odom.twist.twist.linear)))
        if np.linalg.norm(positions[-1] - goal) <= 0.15 and speeds[-1] <= 0.10:
            if inside_s is None:
                inside_s = stamp_s
        else:
            inside_s = None

        # 只有实测连续驻留和任务状态一致才能判定成功。
        while not reports.empty():
            status = reports.get_nowait()
            if status.phase == "FAULT":
                raise RuntimeError(f"navigation fault at {positions[-1]} v={speeds[-1]}\n{status}")
            arrived = status.phase == "ARRIVED"
        if arrived and inside_s is not None and stamp_s - inside_s >= SETTLE_S:
            break
    else:
        if not positions:
            raise RuntimeError("no feedback after goal")
        raise RuntimeError(f"navigation timeout at {positions[-1]}, {status.phase}, {status.outcome}")

    direct = clearance(scene, [positions[0], goal])
    executed = clearance(scene, positions)
    extent = rospy.get_param("/planner/half_extent_m")
    distance = float(np.linalg.norm(positions[0] - goal))
    if distance <= rospy.get_param("/boundary_mapping/range") or direct + SPACING_M / 2 >= extent or executed <= extent:
        raise RuntimeError(f"expected blocked direct path and clear execution: {distance}, {direct}, {executed}")
    if not status.joins or not status.searches or status.max_join_error > 1e-7 or status.generation != 1:
        raise RuntimeError(f"missing continuous replanning or A* detour {status}")
    # 单独记录正常重规划、预留制动与真实接管。异步回收和换轨是两个不同事件。
    events = []
    while not cycles.empty():
        event = cycles.get_nowait()
        events.append({key: getattr(event, key) for key in event.__slots__ if key != "header"})
    stamps = []
    while not commands.empty():
        stamps.append(commands.get_nowait().header.stamp.to_sec())
    if len(stamps) < 2 or not events:
        raise RuntimeError("missing execution diagnostics")
    return dict(goal_m=goal.tolist(), distance_m=distance, elapsed_s=stamp_s - message.header.stamp.to_sec(),
                measured_frames=len(positions), length_m=float(np.linalg.norm(np.diff(positions, axis=0), axis=1).sum()),
                min_clearance_lower_m=executed, direct_sample_distance_m=direct + SPACING_M / 2,
                max_speed_m_s=float(max(speeds)), final_speed_m_s=float(speeds[-1]),
                final_error_m=float(np.linalg.norm(positions[-1] - goal)), settled_s=stamp_s - inside_s,
                committed=status.sequence, joined=status.joins, max_join_error=status.max_join_error,
                searches=status.searches, brakes=status.brakes, revoked=status.revoked, rejected=status.rejected,
                replans=status.replans, replacements=status.replacements, urgent_attempts=status.urgent_attempts,
                forecasts=status.forecasts, reserves=status.reserves, recoveries=status.recoveries,
                reused_plans=status.reused_plans, reused_edges=status.reused_edges, reused_boxes=status.reused_boxes,
                max_position_error_m=status.max_position_error_m, max_velocity_error_m_s=status.max_velocity_error_m_s,
                max_acceleration_error_m_s2=status.max_acceleration_error_m_s2, max_jerk_error_m_s3=status.max_jerk_error_m_s3,
                max_command_gap_s=float(np.max(np.diff(stamps))), cycles=events)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--goal", type=float, nargs=AXES, default=[36.0, 0.0, 2.0])
    parser.add_argument("--spatial", action="store_true")
    parser.add_argument("--cycles", action="store_true", help="包含逐次后台与安全复核计时")
    args = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node("click_forest_check")
    report = run(np.asarray(args.goal), args.spatial)
    if not args.cycles:
        report.pop("cycles")
    print(json.dumps(report, allow_nan=False))
