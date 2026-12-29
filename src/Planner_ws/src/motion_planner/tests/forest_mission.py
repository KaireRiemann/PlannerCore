#!/usr/bin/env python3
"""同一张滚动地图连续下发多个目标，不重启节点。"""

import argparse
import csv
import json
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
import time
from queue import Queue

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from motion_planner.msg import NavigationStatus, PlanningCycle
from nav_msgs.msg import Odometry

from click_forest import SETTLE_S, TIMEOUT_S, WORLD, clearance, load_scene, xyz

GOALS_M = [(14.0, 0.0, 2.0), (16.0, 0.0, 2.3), (17.0, 0.0, 2.0), (13.0, -5.0, 2.0)]
LONG_GOALS_M = [(36.0, 0.0, 2.0), (-18.0, -3.0, 2.0), (36.0, -9.0, 2.3)]
REPEAT_GOALS_M = [(14.0, 0.0, 2.0), (14.0, 0.0, 2.0), (0.0, 0.0, 2.0)]
HOVER_GOALS_M = [(18.4014, -1.59064, 2.0), (40.2727, -4.41998, 2.0)]
HOVER_S = 7.2
POSITION_M = 0.15
SPEED_M_S = 0.10


@dataclass
class Arrival:
    """一段任务的实际里程计、到达状态和速度统计。"""
    positions: list
    status: NavigationStatus
    summary: dict

    def is_valid(self):
        """@brief 检查本段实际到达和测量区间。
        @return 至少两帧且驻留前的时间为正时为真。
        """
        return (len(self.positions) >= 2 and self.status.phase == "ARRIVED"
                and self.summary["duration_s"] > 0)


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
    speeds = []
    stamps = []
    inside_s = None
    latest = None
    deadline = time.monotonic() + TIMEOUT_S
    while time.monotonic() < deadline:
        sample = samples.get(timeout=TIMEOUT_S)
        if sample.header.stamp < message.header.stamp:
            continue
        positions.append(xyz(sample.pose.pose.position))
        stamp_s = sample.header.stamp.to_sec()
        stamps.append(stamp_s)
        speeds.append(float(np.linalg.norm(xyz(sample.twist.twist.linear))))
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
            # 截至首次连续驻留的起点，保留加减速、重试等待与中间停顿。
            count = int(np.searchsorted(stamps, inside_s, side="right"))
            motion = speeds[:count]
            length_m = float(np.linalg.norm(np.diff(positions, axis=0), axis=1).sum())
            duration_s = inside_s - message.header.stamp.to_sec()
            if duration_s <= 0 or not motion:
                raise RuntimeError("missing motion interval")
            # 距离增量统计真实倒退，最大值按本段迄今最接近目标的位置计算。
            distances_m = np.linalg.norm(np.asarray(positions) - target_m, axis=1)
            retreat_m = float(np.maximum(np.diff(distances_m), 0).sum())
            max_retreat_m = float(np.max(distances_m - np.minimum.accumulate(distances_m)))
            summary = dict(retreat_m=retreat_m, max_retreat_m=max_retreat_m,
                           duration_s=duration_s, length_m=length_m, mean_speed_m_s=length_m / duration_s,
                           median_speed_m_s=float(np.median(motion)), peak_speed_m_s=max(motion),
                           frames=len(motion), above_five=sum(speed >= 5.0 for speed in motion),
                           max_odom_gap_s=float(max(np.diff(stamps))))
            return Arrival(positions, latest, summary)
    raise RuntimeError(f"mission timeout at goal {generation}, {latest}")


def summarize(events):
    """@brief 按作业、复核周期和唯一地图版本分别计算分位数。
    @param events 时间顺序的规划遥测。
    @return 各阶段的毫秒分位数和候选统计，空总体省略。
    """
    jobs = [event for event in events if event.completed]
    reviews = [event for event in events if event.reviewed]
    scans = {}
    for event in events:
        if event.revision:
            scans.setdefault(event.revision, event)
    groups = [(jobs, ("reuse_ms", "search_ms", "corridor_ms", "guide_ms", "solve_ms", "verify_ms",
                      "backup_ms", "selection_ms", "worker_ms", "iterations")),
              (reviews, ("safety_ms", "controller_ms")),
              ([event for event in jobs if event.exit_speed_m_s > 0], ("exit_speed_m_s",)),
              ([event for event in events if event.rolling_latency_ms > 0],
               ("rolling_worker_ms", "rolling_latency_ms")),
              ([event for event in reviews if event.reserve_ms > 0], ("reserve_ms",)),
              (list(scans.values()), ("mapping_ms", "snapshot_ms", "map_age_ms")),
              ([event for event in jobs if event.outcome == "READY"], ("guide_length_m", "reused_m"))]
    metrics = {}
    for rows, keys in groups:
        if not rows:
            continue
        for key in keys:
            values = [getattr(row, key) for row in rows]
            metrics[key] = dict(count=len(values), mean=float(np.mean(values)),
                                p50_p95_p99_max=np.percentile(values, [50, 95, 99, 100]).tolist())
    frontend = {key: sum(getattr(event, key) for event in jobs)
                for key in ("comparisons", "reroutes", "pruned", "candidates", "feasible", "solves",
                            "warm_solves", "shared_regions", "historical_regions", "reconnected",
                            "carry_verified", "kept_after_failure")}
    frontend["multiple_solved"] = sum(event.solves > 1 for event in jobs)
    frontend["multiple_feasible"] = sum(event.feasible > 1 for event in jobs)
    scheduling = {key: sum(getattr(event, key) for event in events)
                  for key in ("skipped", "refreshed", "preempted", "optimized_stop")}
    return dict(metrics=metrics, frontend=frontend, scheduling=scheduling, outcomes=Counter(event.outcome for event in jobs),
                replans=Counter(event.outcome for event in jobs if event.replan),
                prepared=Counter(event.backup_pieces for event in jobs if event.outcome == "READY"))


def save_cycles(cycles, cycles_path):
    """@brief 任务结束或异常时导出已收取的规划阶段与候选，失败样本保留原异常。
    @param cycles 订阅回调按到达顺序写入的遥测队列，调用方独占消费。
    @param cycles_path 可选的周期 CSV 路径，候选明细保存在同目录。
    @return 本次从队列取出的消息，未收到遥测时为空列表。
    """
    # 先保存原始遥测，汇总时避免重复计算同一版本的建图时间。
    events = []
    while not cycles.empty():
        events.append(cycles.get_nowait())
    if cycles_path and events:
        fields = [key for key in events[0].__slots__ if key not in ("header", "trials")]
        with Path(cycles_path).open("w", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(["stamp_ns"] + fields)
            for event in events:
                writer.writerow([event.header.stamp.to_nsec()] + [getattr(event, key) for key in fields])
        # 逐候选独立输出，保留作业时戳，防止累计接受步被误读为单次求解。
        with Path(cycles_path).with_suffix(".trials.csv").open("w", newline="") as output:
            writer = csv.writer(output)
            writer.writerow(["stamp_ns", "source", "pieces", "steps", "evaluations", "stop",
                             "first_clear", "best_step", "certified", "selected", "solve_ms"])
            for event in events:
                for trial in event.trials:
                    writer.writerow([event.header.stamp.to_nsec(), trial.source, trial.pieces, trial.steps,
                                     trial.evaluations, trial.stop, next(iter(trial.first_clear), None),
                                     next(iter(trial.best_step), None), trial.certified, trial.selected,
                                     trial.solve_ms])
    return events


def run(goals=GOALS_M, cycles_path=None, planar=False, hover_s=0.0):
    """@brief 在未接收过目标的会话中依次飞往给定目的地。
    @param goals 按顺序下发的世界系米制目标。
    @param cycles_path 可选的逐作业 CSV 文件路径。
    @param planar 是否用 RViz 点击话题，所有目标的验证高度必须与仿真设置相同。
    @param hover_s 各段间悬停时长（秒），不计入下一段飞行时间。
    @return 各段累计状态及独立森林点云净空下界，失败抛异常。
    """
    scene = load_scene()
    reports = Queue()
    cycles = Queue()
    rospy.Subscriber("/planner/cycles", PlanningCycle, cycles.put)
    samples = Queue()
    rospy.Subscriber("/planner/navigation", NavigationStatus, reports.put)
    rospy.Subscriber("/Odometry", Odometry, samples.put)
    goal_topic = "/planner/click" if planar else "/move_base_simple/goal"
    publisher = rospy.Publisher(goal_topic, PoseStamped, queue_size=1)
    deadline = time.monotonic() + TIMEOUT_S
    while time.monotonic() < deadline:
        status = reports.get(timeout=TIMEOUT_S)
        if status.generation:
            raise RuntimeError("use a fresh simulation")
        if status.phase == "WAIT_GOAL" and status.map_revision >= 5 and publisher.get_num_connections():
            break
    else:
        raise RuntimeError("no idle map")

    # 每一段都检查独立真值，保留跨目标不清零的接续计数。
    extent_m = rospy.get_param("/planner/half_extent_m")
    results = []
    counters = ("joins", "replans", "replacements", "forecasts", "reserves", "recoveries", "brakes",
                "emergencies", "revoked", "reused_plans", "reused_edges", "reused_boxes", "rejected", "channel_switches")
    continuity = ("max_position_error_m", "max_velocity_error_m_s", "max_acceleration_error_m_s2",
                  "max_jerk_error_m_s3")
    try:
        for generation, target_m in enumerate(goals, start=1):
            if generation > 1 and hover_s > 0:
                rospy.sleep(hover_s)
            previous = status
            arrival = visit(publisher, reports, samples, generation, target_m)
            if not arrival.is_valid():
                raise RuntimeError("invalid arrival measurements")
            positions = arrival.positions
            status = arrival.status
            leg = arrival.summary
            distance_m = clearance(scene, positions)
            if distance_m <= extent_m or status.max_join_error > 1e-7:
                raise RuntimeError(f"clearance or continuity failed at goal {generation}")
            leg.update({key: getattr(status, key) - getattr(previous, key) for key in counters})
            leg.update(goal_m=target_m, generation=status.generation, sequence=status.sequence,
                       min_clearance_lower_m=distance_m, direct_lower_m=clearance(scene, [positions[0], target_m]),
                       max_join_error=status.max_join_error)
            results.append(leg)
    finally:
        events = save_cycles(cycles, cycles_path)
    return dict(legs=results, continuity={key: getattr(status, key) for key in continuity},
                telemetry=summarize(events))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--repeat-click", action="store_true", help="按默认高度重复点击同一点后返回起点")
    mode.add_argument("--hover", action="store_true", help="复现非栅格目标悬停后再飞 22.05 米")
    mode.add_argument("--long", action="store_true", help="连续三段跨雷达量程的长航程任务")
    parser.add_argument("--cycles", help="输出每个诊断周期的 CSV 文件")
    arguments = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node("forest_mission_check")
    goals_m = LONG_GOALS_M if arguments.long else GOALS_M
    if arguments.repeat_click:
        goals_m = REPEAT_GOALS_M
    if arguments.hover:
        goals_m = HOVER_GOALS_M
    result = run(goals_m, arguments.cycles, planar=arguments.repeat_click or arguments.hover,
                 hover_s=HOVER_S if arguments.hover else 0.0)
    print(json.dumps(result, allow_nan=False))
