#!/usr/bin/env python3
"""真实 boundary_mapping 与预测节点的隔离 ROS 测试。"""
import math
from queue import Queue
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from trajectory_predictor.msg import PredictionArray

STEP_S = 0.1
WIDTH_M = 0.25
START_S = 20
DEPTH_M = 3
HEIGHT_M = 2 + WIDTH_M / 2
TIMEOUT_S = 12
WARMUP = 3
SCANS = 8


def target(frame: int, depth_m: float):
    """@brief 三条射线对应竖直排列的三个目标格心，背景与前景方向相同。
    @param frame 目标横穿帧序号。
    @param depth_m X 方向相对雷达距离（米）。
    @return 世界系 XYZ 点列（米）。
    """
    offset = WIDTH_M / 2
    spacing = WIDTH_M * depth_m / DEPTH_M
    return [(offset + depth_m, offset + frame * spacing, HEIGHT_M + level * spacing)
            for level in (-1, 0, 1)]


class Integration(unittest.TestCase):
    def test_mapping(self):
        """@brief 先看清背景再横穿，验证第一帧出候选、同一 ID 和带时间的神经预测。"""
        received = Queue()
        subscriber = rospy.Subscriber("/trajectory_predictor/predictions", PredictionArray, received.put)
        cloud = rospy.Publisher("/cloud_registered", PointCloud2, queue_size=1)
        odom = rospy.Publisher("/Odometry", Odometry, queue_size=1)
        deadline = time.monotonic() + TIMEOUT_S
        while not all(topic.get_num_connections() for topic in (subscriber, cloud, odom)):
            self.assertLess(time.monotonic(), deadline)
            rospy.sleep(STEP_S)

        # 使用超量程端点只提供前段穿越，不将背景误认作第二个目标。
        background = [point for frame in range(SCANS) for point in target(frame, 3 * DEPTH_M)]
        target_id = None
        for frame in range(-WARMUP, SCANS + 1):
            stamp = rospy.Time.from_sec(START_S + frame * STEP_S)
            header = Header(stamp=stamp, frame_id="world")
            pose = Odometry(header=header)
            pose.pose.pose.position = Point(WIDTH_M / 2, WIDTH_M / 2, HEIGHT_M)
            pose.pose.pose.orientation.w = 1
            points = background if frame < 0 or frame == SCANS else target(frame, DEPTH_M)
            odom.publish(pose)
            cloud.publish(create_cloud_xyz32(header, points))
            result = received.get(timeout=TIMEOUT_S)
            self.assertEqual(result.header.stamp, stamp)
            self.assertEqual(result.header.frame_id, "world")
            if frame < 0:
                self.assertFalse(result.predictions)
                continue

            # 只有背景时单列缺测估计，最后真实采样时间不能随外推刷新。
            if frame == SCANS:
                self.assertFalse(result.predictions)
                coast, = result.coasts
                self.assertEqual(coast.id, target_id)
                self.assertAlmostEqual((stamp - coast.last_observation).to_sec(), STEP_S)
                continue
            self.assertFalse(result.coasts)

            # 只允许真实命中启动预测；后续走过 hold、CV、自适应融合三条路径。
            self.assertEqual(len(result.predictions), 1)
            item, = result.predictions
            if target_id is None:
                target_id = item.id
                self.assertEqual(item.method, "hold")
            self.assertEqual(target_id, item.id)
            self.assertAlmostEqual(item.observed.y, WIDTH_M / 2 + frame * WIDTH_M)
            self.assertEqual(item.observations, frame + 1)
            self.assertEqual(len(item.future), 12)
            self.assertAlmostEqual(result.step.to_sec(), STEP_S)
            self.assertTrue(all(math.isfinite(value) for pt in item.future for value in (pt.x, pt.y, pt.z)))
            if frame == 1:
                self.assertEqual(item.method, "cv")
            if frame >= 3:
                self.assertEqual(item.method, "adaptive")
                self.assertGreater(item.future[-1].y, item.observed.y)


if __name__ == "__main__":
    rospy.init_node("predictor_check")
    rostest.rosrun("trajectory_predictor", "predictor_mapping", Integration)
