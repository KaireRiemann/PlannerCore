#!/usr/bin/env python3
"""同一时钟驱动两个实际 ROS 预测节点，保存完整观测、外推和真值供离线评估。"""
from dataclasses import replace
import math
import gzip
import json
from pathlib import Path
from queue import Queue
import time
import zlib

import rospy
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from trajectory_predictor.msg import PredictionArray, Target, TargetArray
from visualization_msgs.msg import MarkerArray

from perdictor.io.readiness import tracker_linked
from perdictor.io.scene import flight_scans, markers, scans
from perdictor.simulation.flight import FOREST_CYCLE, View, airborne, beside_route
from perdictor.simulation.rays import arena, render
from perdictor.simulation.scene import LENGTH, ORIGIN_M, SENSOR_STEP_S, WARMUP, generate

START_S = 100
BREAK_S = 2
TIMEOUT_S = 45
TOPICS = {"mapping": "/trajectory_predictor/predictions", "oracle": "/oracle/trajectory_predictor/predictions"}


def xyz(point: Point) -> list:
    """@brief 保持 ROS 的世界坐标轴顺序。
    @param point 世界系点（米）。
    @return 独立 XYZ 数值列表。
    """
    return [point.x, point.y, point.z]


def record(message: PredictionArray) -> dict:
    """@brief 保存未经过真值选择的整批预测和外推。
    @param message 当前同戳预测消息，单位为米。
    @return JSON 可编码的候选与独立缺测估计。
    """
    observed = [dict(id=item.id, method=item.method, count=item.observations, center=xyz(item.observed),
                     future=[xyz(point) for point in item.future]) for item in message.predictions]
    coasts = [dict(id=item.id, center=xyz(item.estimated),
                   age_s=(message.header.stamp - item.last_observation).to_sec()) for item in message.coasts]
    # 保存实测对应的逐步分位数，旧模型没有区间时保持归档格式。
    for item, record_item in zip(message.predictions, observed):
        if item.radius90_m:
            record_item["radius90_m"] = list(item.radius90_m)
    result = dict(observed=observed, coasts=coasts)
    if message.rejected_ids:
        result["rejected"] = list(message.rejected_ids)
    return result


class Simulation:
    def __init__(self):
        """@brief 使用独立场景话题，等待全部收发端接通，超时拒绝测量。"""
        self.cloud = rospy.Publisher("~cloud", PointCloud2, queue_size=1)
        self.odom = rospy.Publisher("~odom", Odometry, queue_size=1)
        self.truth = rospy.Publisher("~truth", TargetArray, queue_size=1)
        self.visual = rospy.Publisher("~markers", MarkerArray, queue_size=1)
        self.queues = {name: Queue() for name in TOPICS}
        self.subscribers = [rospy.Subscriber(topic, PredictionArray, self.queues[name].put)
                            for name, topic in TOPICS.items()]
        self.settings = {name: rospy.get_param("~" + name)
                         for name in ("environment", "seed", "episodes", "mode", "device", "pace",
                                      "frontend", "geometry", "fusion", "flight", "empty",
                                      "mobile", "consistency", "learned", "adaptive_range",
                                      "search", "occlusion", "accumulate", "imm", "reidentify",
                                      "quality", "screen", "refine")}
        if self.settings["frontend"] not in ("mapping", "cloud"):
            raise ValueError("Expected mapping or cloud")
        if self.settings["environment"] not in ("arena", "forest") or self.settings["episodes"] <= 0:
            raise ValueError("Invalid scene settings")
        self.background = []
        if self.settings["environment"] == "forest":
            reader = flight_scans if self.settings["flight"] else scans
            self.background = reader(Path(rospy.get_param("~bag")))

        # 避免节点尚未加载权重时首帧丢失。
        deadline = time.monotonic() + TIMEOUT_S
        links = [self.cloud, self.odom, self.truth, *self.subscribers]
        check_tracker = self.settings["frontend"] == "cloud"
        while not all(link.get_num_connections() for link in links) or (check_tracker and not tracker_linked()):
            if time.monotonic() > deadline:
                raise TimeoutError("Missing ROS scene connection")
            rospy.sleep(SENSOR_STEP_S)

    def view(self, index: int) -> View:
        """@brief 按同一采样序号选择世界系光心和对应的静态环境回波。
        @param index 含预热的非负帧号。
        @return 室内解析扫描或森林实录仿真扫描（米、弧度）。
        """
        if not self.settings["flight"]:
            points = self.background[index % WARMUP] if self.background else arena(index)
            return View(ORIGIN_M, 0., points)
        if self.background:
            offset = index if index < WARMUP else WARMUP + (index - WARMUP) % FOREST_CYCLE
            return self.background[offset]
        view = airborne(index)
        return replace(view, points_m=arena(index, view.origin_m, view.yaw_rad))

    def exchange(self, episode: int, frame: int, objects: list) -> dict:
        """@brief 串行发送一次世界系观测，仅独立对照节点收到当前真值。
        @param episode 独立场景编号。
        @param frame 动态段帧号，负值为预热。
        @param objects 当前三维实体，预热为空。
        @return 两条链路的原始结果及截获射线数，丢帧、错序或时间轴错误即失败。
        """
        index = frame + WARMUP
        elapsed_s = (episode * (WARMUP + LENGTH) + index) * SENSOR_STEP_S
        stamp = rospy.Time.from_sec(START_S + episode * BREAK_S + elapsed_s)
        header = Header(frame_id="world", stamp=stamp)
        view = self.view(index)
        scan = render(view.points_m, objects, frame, view.origin_m)
        pose = Odometry(header=header)
        pose.pose.pose.position = Point(*view.origin_m)
        pose.pose.pose.orientation.z = math.sin(view.yaw_rad / 2)
        pose.pose.pose.orientation.w = math.cos(view.yaw_rad / 2)
        current = [Target(id=body.identity, center=Point(*body.centers_m[frame])) for body in objects]
        cloud = create_cloud_xyz32(header, scan.points_m)
        checksum = zlib.crc32(cloud.data)
        start_ns = time.perf_counter_ns()
        self.truth.publish(TargetArray(header=header, targets=current))
        self.odom.publish(pose)
        self.cloud.publish(cloud)

        # 保持单帧在途，禁止用未来帧补当前响应。
        replies = {key: queue.get(timeout=TIMEOUT_S) for key, queue in self.queues.items()}
        elapsed_ns = time.perf_counter_ns() - start_ns
        for result in replies.values():
            if result.header.stamp != stamp or result.header.frame_id != "world":
                raise ValueError("Mismatched frame")
            if abs(result.step.to_sec() - SENSOR_STEP_S) > 1e-9:
                raise ValueError("Mismatched horizon step")
        if self.visual.get_num_connections():
            self.visual.publish(markers(header, objects, frame, replies))
        return dict(frame=frame, elapsed_ns=elapsed_ns, echoes=scan.counts,
                    origin_m=view.origin_m.tolist(), yaw_rad=view.yaw_rad,
                    stamp_ns=stamp.to_nsec(), cloud_crc32=checksum,
                    **{name: record(result) for name, result in replies.items()})

    def run(self):
        """@brief 各段先预热背景，随后依次完成所有预测；全部成功才写出压缩记录。"""
        runs = []
        for episode in range(self.settings["episodes"]):
            objects = generate(self.settings["seed"], episode)
            if self.settings["flight"] and self.background:
                objects = beside_route(objects)
            if self.settings["empty"]:
                objects = []
            truth = [dict(id=body.identity, shape=body.shape, motion=body.motion, half=body.half_m.tolist(),
                          centers=body.centers_m.tolist()) for body in objects]
            rows = []
            for frame in range(-WARMUP, LENGTH):
                start_s = time.monotonic()
                rows.append(self.exchange(episode, frame, objects if frame >= 0 else []))
                if self.settings["pace"]:
                    time.sleep(max(0., SENSOR_STEP_S - (time.monotonic() - start_s)))
            runs.append(dict(objects=truth, frames=rows))
            rospy.loginfo("Completed episode %d", episode + 1)

        destination = Path(rospy.get_param("~report"))
        with gzip.open(destination, "wt", encoding="utf8") as stream:
            json.dump(dict(settings=self.settings, runs=runs), stream, allow_nan=False)
        rospy.loginfo("Complete paired ROS traces saved to %s", destination)


if __name__ == "__main__":
    rospy.init_node("scene")
    Simulation().run()
