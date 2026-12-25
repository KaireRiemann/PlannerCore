#!/usr/bin/env python3
"""原始雷达系与世界系跨节点补偿测试。"""
from queue import Queue
import time
import unittest

import numpy as np
import rospy
import rostest
from geometry_msgs.msg import Point, Quaternion
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from trajectory_predictor.msg import PredictionArray, TargetArray

from perdictor.core.model import HORIZON
from perdictor.io.readiness import tracker_linked
from perdictor.simulation.flight import airborne
from perdictor.simulation.rays import arena, render
from perdictor.simulation.scene import SENSOR_STEP_S, WARMUP, generate

TIMEOUT_S = 20
SEED = 2301
CENTER_LIMIT_M = .15
TRACK_FRAMES = 5


class Mobile(unittest.TestCase):
    def test_local_cloud(self):
        """@brief 在变化航向和光心下仅发雷达系回波，核验世界系预测、编号、失联与时间轴。"""
        received = Queue()
        accepted = Queue()
        filtered = rospy.Subscriber("/trajectory_predictor/accepted", TargetArray, accepted.put)
        output = rospy.Subscriber("/trajectory_predictor/predictions", PredictionArray, received.put)
        pose = rospy.Publisher("/Odometry", Odometry, queue_size=1)
        cloud = rospy.Publisher("/test/local", PointCloud2, queue_size=1)
        deadline = time.monotonic() + TIMEOUT_S
        while not all(link.get_num_connections() for link in (output, filtered, pose, cloud)) or not tracker_linked():
            self.assertLess(time.monotonic(), deadline)
            rospy.sleep(SENSOR_STEP_S)

        # 选取球体，解析几何中心不依赖可见表面朝向。
        sphere = next(body for body in generate(SEED, 2) if body.shape == "sphere")
        identity = None
        for index in range(WARMUP + TRACK_FRAMES + 1):
            frame = index - WARMUP
            view = airborne(index)
            stamp = rospy.Time.from_sec((index + 1) * SENSOR_STEP_S)
            rotation = Rotation.from_euler("z", view.yaw_rad)
            odom = Odometry(header=Header(stamp=stamp, frame_id="world"), child_frame_id="lidar")
            odom.pose.pose.position = Point(*view.origin_m)
            odom.pose.pose.orientation = Quaternion(*rotation.as_quat())
            background = arena(index, view.origin_m, view.yaw_rad)
            scan = render(background, [sphere] if frame >= 0 else [], frame, view.origin_m)
            local = rotation.inv().apply(scan.points_m - view.origin_m)

            # 最后一帧无回波，不能重复发布最后一次实测。
            pose.publish(odom)
            points = [] if frame == TRACK_FRAMES else local
            cloud.publish(create_cloud_xyz32(Header(stamp=stamp, frame_id="lidar"), points))
            response = received.get(timeout=TIMEOUT_S)
            self.assertEqual(response.header.frame_id, "world")
            self.assertEqual(response.header.stamp, stamp)
            visible = accepted.get(timeout=TIMEOUT_S)
            self.assertEqual(visible.header.stamp, stamp)
            self.assertEqual([obj.id for obj in visible.targets], [obj.id for obj in response.predictions])
            self.assertEqual(len(visible.quality), len(visible.targets))
            if frame < 0 or frame == TRACK_FRAMES:
                self.assertFalse(response.predictions)
                continue
            item, = response.predictions
            self.assertEqual(item.method, "quality")
            self.assertEqual(len(item.radius90_m), HORIZON)
            self.assertEqual(visible.targets[0].center, item.observed)
            self.assertTrue(np.isfinite(item.radius90_m).all())
            self.assertTrue(np.all(np.asarray(item.radius90_m) > 0.))
            if identity is None:
                identity = item.id
            self.assertEqual(item.id, identity)
            center = item.observed
            error = np.linalg.norm(sphere.centers_m[frame] - [center.x, center.y, center.z])
            self.assertLess(error, CENTER_LIMIT_M)
        coast, = response.coasts
        self.assertEqual(coast.id, identity)


if __name__ == "__main__":
    rospy.init_node("mobile_check")
    rostest.rosrun("trajectory_predictor", "predictor_mobile", Mobile)
