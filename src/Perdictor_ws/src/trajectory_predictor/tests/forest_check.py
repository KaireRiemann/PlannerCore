#!/usr/bin/env python3
"""可选的森林扫描端到端回放。必须由 rostest 在独立主节点启动。"""
from copy import deepcopy
import json
from pathlib import Path
from queue import Queue
import time
import unittest

import numpy as np
import rosbag
import rospy
import rostest
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from trajectory_predictor.msg import PredictionArray

from perdictor.io.ros import decode_cloud

ORIGIN_M = np.array([0., 0., 2.])
HALF_M = np.array([0.2, 0.25, 0.85])
GRID_M = 0.25
DEPTHS_M = (2, 4, 6, 3, 5, 7)
CYCLE = 10
CROSSING = 13
STEP_S = 0.1
SPEED_M_S = 2.5
LOOKAHEAD = 3
TIMEOUT_S = 15
RESET_S = 2
FOREST_FRAMES = 61


def center(depth_m: int, frame: int) -> np.ndarray:
    """@brief 与动态障碍物分析使用同一条合成横穿轨迹。
    @param depth_m 箱体中心的世界 X 坐标（米）。
    @param frame 从零开始的横穿帧号。
    @return 世界系中心（米）。
    """
    elapsed_s = (frame - (CROSSING - 1) / 2) * STEP_S
    return ORIGIN_M + np.array([depth_m, SPEED_M_S * elapsed_s, 0.])


def clip(points_m: np.ndarray, box_m: np.ndarray) -> np.ndarray:
    """@brief 将现有有效回波截断到箱体近表面，不为无回波方向补点。
    @param points_m 静止位置的原始世界系回波（米）。
    @param box_m 世界系箱体中心（米）。
    @return 独立的替换后回波数组。
    """
    rays = points_m - ORIGIN_M
    offset = box_m - ORIGIN_M
    parallel = rays == 0
    outside = (parallel & (np.abs(offset) > HALF_M)).any(axis=1)
    divisor = np.where(parallel, 1., rays)
    lower = (offset - HALF_M) / divisor
    upper = (offset + HALF_M) / divisor

    # 平行且在面内的轴不限制射线区间，交点必须处于有效线段内。
    entry = np.where(parallel, 0., np.minimum(lower, upper)).max(axis=1)
    exit_fraction = np.where(parallel, 1., np.maximum(lower, upper)).min(axis=1)
    hit = (~outside) & (entry <= exit_fraction) & (entry >= 0) & (entry < 1)
    output = points_m.copy()
    output[hit] = ORIGIN_M + entry[hit, None] * rays[hit]
    return output


def vector(point) -> np.ndarray:
    """@brief 提取世界坐标用于误差评价。
    @param point 借用 ROS Point（米）。
    @return 三维位置副本（米）。
    """
    return np.array([point.x, point.y, point.z])


class Forest(unittest.TestCase):
    def exchange(self, odom, scan) -> PredictionArray:
        """@brief 逐帧等待预测返回，避免回放速度导致的队列丢帧。
        @param odom 借用世界系位姿。
        @param scan 世界系回波，与位姿同一采样时刻。
        @return 同戳结果，超时或错序令本次测试失败。
        """
        self.poses.publish(odom)
        self.clouds.publish(scan)
        response = self.received.get(timeout=TIMEOUT_S)
        self.assertEqual(response.header.stamp, scan.header.stamp)
        for name, queue in self.observations.items():
            message = queue.get(timeout=TIMEOUT_S)
            self.assertEqual(message.header.stamp, scan.header.stamp)
            self.captures[f"{self.sequence}_{name}"] = decode_cloud(message).astype(np.float32)
        self.sequence += 1
        return response

    def crossing(self, depth_m: int, base_s: int) -> dict:
        """@brief 背景预热后只按当前中心匹配，未输出、非网络阶段单独统计。
        @param depth_m 箱体中心深度（米）。
        @param base_s 独立测试段的起始秒数。
        @return 每帧候选数量、匹配编号和有真值的短时预测误差。
        """
        rows = []
        for index in range(CYCLE + CROSSING):
            frame = index - CYCLE
            points = self.frames[index % CYCLE]
            if frame >= 0:
                points = clip(points, center(depth_m, frame))
            pose = deepcopy(self.initial_pose)
            pose.header.stamp = rospy.Time.from_sec(base_s + index * STEP_S)
            response = self.exchange(pose, create_cloud_xyz32(pose.header, points))
            if frame < 0:
                continue

            # 近邻仅按当前观测选择，绝不通过未来真值选最好轨迹。
            row = dict(frame=frame, candidates=len(response.predictions),
                       truth_m=center(depth_m, frame).tolist())
            row["echoes"] = int(np.count_nonzero(np.any(points != self.frames[index % CYCLE], axis=1)))
            row["coasts"] = [dict(id=item.id, estimated_m=vector(item.estimated).tolist(),
                                  age_s=(response.header.stamp - item.last_observation).to_sec())
                             for item in response.coasts]
            rows.append(row)
            expected = center(depth_m, frame)
            nearby = [item for item in response.predictions
                      if (np.abs(vector(item.observed) - expected) <= HALF_M + GRID_M / 2).all()]
            if not nearby:
                continue
            closest = min(nearby, key=lambda item: np.linalg.norm(vector(item.observed) - expected))
            row.update(target_id=closest.id, method=closest.method, observed_m=vector(closest.observed).tolist(),
                       future_m=[vector(pt).tolist() for pt in closest.future[:LOOKAHEAD]])
            if frame + LOOKAHEAD < CROSSING:
                future = center(depth_m, frame + LOOKAHEAD)
                row["error_m"] = float(np.linalg.norm(vector(closest.future[LOOKAHEAD - 1]) - future))
        return dict(depth_m=depth_m, frames=rows)

    def test_forest(self):
        """@brief 单线程经过真实 ROS 建图节点，保留静态误候选和全部横穿失败帧。"""
        # 可选记录同帧原始候选输入，用于分离检测、关联和预测阶段的影响。
        capture = rospy.get_param("~capture", "")
        self.sequence = 0
        self.captures = {}
        self.observations = {}
        taps = []
        if capture:
            for name in ("hit", "clear"):
                queue = Queue()
                self.observations[name] = queue
                taps.append(rospy.Subscriber("/boundary_mapping/observed_" + name, PointCloud2, queue.put))
        self.received = Queue()
        subscriber = rospy.Subscriber("/trajectory_predictor/predictions", PredictionArray, self.received.put)
        self.clouds = rospy.Publisher("/cloud_registered", PointCloud2, queue_size=1)
        self.poses = rospy.Publisher("/Odometry", Odometry, queue_size=1)
        deadline = time.monotonic() + TIMEOUT_S
        while not all(pub.get_num_connections() for pub in (subscriber, self.clouds, self.poses, *taps)):
            self.assertLess(time.monotonic(), deadline)
            rospy.sleep(STEP_S)

        # 按录包原始同戳配对，保存起步静止时的十帧输入。
        self.frames = []
        static = []
        static_coasts = []
        with rosbag.Bag(rospy.get_param("~bag")) as bag:
            poses = {msg.header.stamp: msg for _, msg, _ in bag.read_messages(topics=["/Odometry"])}
            for _, cloud, _ in bag.read_messages(topics=["/cloud_registered"]):
                pose = poses[cloud.header.stamp]
                if len(self.frames) < CYCLE:
                    np.testing.assert_allclose(vector(pose.pose.pose.position), ORIGIN_M)
                    self.initial_pose = pose
                    self.frames.append(decode_cloud(cloud))
                response = self.exchange(pose, cloud)
                static.append(len(response.predictions))
                static_coasts.append(len(response.coasts))
        self.assertEqual(len(static), FOREST_FRAMES)

        # 时间间隔超过近期证据和关联窗口，不继承上一测试段轨迹。
        start_s = int(max(poses).to_sec()) + RESET_S
        scenes = []
        for depth in DEPTHS_M:
            scenes.append(self.crossing(depth, start_s))
            start_s += int((CYCLE + CROSSING) * STEP_S) + RESET_S
        if capture:
            np.savez_compressed(capture, **self.captures)
        report = dict(static_candidates=static, static_coasts=static_coasts,
                      horizon_s=LOOKAHEAD * STEP_S, scenes=scenes)
        Path(rospy.get_param("~report")).write_text(json.dumps(report, indent=2) + "\n", encoding="utf8")


if __name__ == "__main__":
    rospy.init_node("forest_predictor_check")
    rostest.rosrun("trajectory_predictor", "forest_audit", Forest)
