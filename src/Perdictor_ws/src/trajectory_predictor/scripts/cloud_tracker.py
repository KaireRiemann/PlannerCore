#!/usr/bin/env python3
"""直接由已配准点云及雷达位姿发布真实观测支持的目标数组。"""
from pathlib import Path
from threading import Lock

import message_filters
import numpy as np
import rospy
import torch
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from scipy.spatial.transform import Rotation
from trajectory_predictor.msg import Target, TargetArray

from perdictor.frontend.detector import Detector
from perdictor.frontend.recovery import Recovery, RecoveryDetector
from perdictor.io.checkpoint import load_patch, load_sparse
from perdictor.frontend.types import Settings
from perdictor.io.ros import decode_cloud, quality_message
from perdictor.frontend.visibility import Visibility

QUEUE_DEPTH = 4
LOG_INTERVAL_S = 2.


class CloudTracker:
    def __init__(self):
        """@brief 单进程同步点云及同刻雷达位姿，设备或配置异常时终止启动。"""
        cfg = Settings(**rospy.get_param("~config"))
        self.frame = rospy.get_param("~frame")
        self.sensor_frame = rospy.get_param("~sensor_frame", "")
        if not self.frame or self.sensor_frame == self.frame:
            raise ValueError("Invalid sensor/world frame configuration")
        visibility = Visibility(**rospy.get_param("~visibility")) if rospy.get_param("~mobile", False) else None
        device = rospy.get_param("~device")
        self.has_quality = False
        if rospy.get_param("~learned", False):
            if visibility is None:
                raise ValueError("The temporal patch model requires a mobile depth history")
            policy = Recovery(**rospy.get_param("~recovery"))
            model = load_patch(Path(rospy.get_param("~patch_weights")))
            self.has_quality = policy.imm and policy.accumulate
            sparse = load_sparse(Path(rospy.get_param("~sparse_weights"))) if policy.accumulate else None
            self.detector = RecoveryDetector(cfg, visibility, policy, model, device, sparse)
            rospy.loginfo("Temporal point classifier on %s, policy %s", device, policy)
        else:
            self.detector = Detector(cfg, device, visibility)
        self.lock = Lock()
        self.publisher = rospy.Publisher("~targets", TargetArray, queue_size=1)
        self.cloud = message_filters.Subscriber("~cloud", PointCloud2, queue_size=QUEUE_DEPTH)
        self.pose = message_filters.Subscriber("~odom", Odometry, queue_size=QUEUE_DEPTH)
        self.sync = message_filters.TimeSynchronizer([self.cloud, self.pose], QUEUE_DEPTH)
        self.sync.registerCallback(self.consume)
        if visibility:
            rospy.loginfo("Mobile cloud tracker in %s, depth history %d", self.frame, visibility.frames)
        else:
            rospy.loginfo("Cloud tracker requires %d initial static scans in %s", cfg.background_frames, self.frame)

    def register(self, cloud: PointCloud2, pose: Odometry, origin: np.ndarray) -> np.ndarray:
        """@brief 按显式坐标契约作同刻刚体自运动补偿，世界系数据避免二次变换。
        @param cloud 同步点云，雷达系输入须预先完成帧内去畸变。
        @param pose 雷达子系在世界系中的位姿消息，不能用未校正外参的机体位姿。
        @param origin 世界系雷达光心（米）。
        @return 独立世界系点集（米），帧名错误、无效四元数拒绝发布。
        """
        expected = self.sensor_frame or self.frame
        if pose.header.frame_id != self.frame or cloud.header.frame_id != expected:
            raise ValueError("Unexpected world or scan frame")
        points = decode_cloud(cloud)
        if not self.sensor_frame:
            return points

        # 里程计描述子系在世界系的位姿。每帧只做一次旋转和平移。
        if pose.child_frame_id != self.sensor_frame:
            raise ValueError("Odometry child must be the LiDAR frame")
        attitude = pose.pose.pose.orientation
        rotation = Rotation.from_quat([attitude.x, attitude.y, attitude.z, attitude.w])
        return rotation.apply(points) + origin

    def consume(self, cloud: PointCloud2, pose: Odometry):
        """@brief 仅处理同戳点云与位姿，校准和无匹配时仍发送空观测，异常帧拒绝发布。
        @param cloud 借用回调期间有效的世界系或雷达系点云，坐标为米。
        @param pose 同帧雷达光心在世界系下的位姿，必须已处理传感器外参。
        """
        with self.lock:
            point = pose.pose.pose.position
            origin = np.array([point.x, point.y, point.z])
            try:
                points = self.register(cloud, pose, origin)
                measured = self.detector.update(cloud.header.stamp.to_nsec(), points, origin)
                quality = []
                if self.has_quality:
                    snapshot = self.detector.evidence(measured, origin)
                    quality = [quality_message(key, data) for key, data in snapshot.items()]
            except (ValueError, RuntimeError, OverflowError, np.linalg.LinAlgError) as error:
                rospy.logerr_throttle(LOG_INTERVAL_S, str(error))
                return
            targets = [Target(id=key, center=Point(*value)) for key, value in measured.items()]
            self.publisher.publish(TargetArray(header=pose.header, targets=targets, quality=quality))


if __name__ == "__main__":
    rospy.init_node("cloud_tracker")
    torch.set_num_threads(1)
    node = CloudTracker()
    rospy.spin()
