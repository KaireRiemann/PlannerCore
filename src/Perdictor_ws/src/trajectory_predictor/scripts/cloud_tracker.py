#!/usr/bin/env python3
"""直接由已配准点云及雷达位姿发布真实观测支持的目标数组。"""
from threading import Lock

import message_filters
import numpy as np
import rospy
import torch
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from trajectory_predictor.msg import Target, TargetArray

from perdictor.frontend.detector import Detector
from perdictor.frontend.types import Settings
from perdictor.io.ros import decode_cloud
from perdictor.frontend.visibility import Visibility

QUEUE_DEPTH = 4
LOG_INTERVAL_S = 2.


class CloudTracker:
    def __init__(self):
        """@brief 单进程同步世界系点云及同刻雷达位置，设备或配置异常时终止启动。"""
        cfg = Settings(**rospy.get_param("~config"))
        self.frame = rospy.get_param("~frame")
        visibility = Visibility(**rospy.get_param("~visibility")) if rospy.get_param("~mobile", False) else None
        self.detector = Detector(cfg, rospy.get_param("~device"), visibility)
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

    def consume(self, cloud: PointCloud2, pose: Odometry):
        """@brief 仅处理同戳世界系配对，校准和无匹配时仍发送空观测，异常帧拒绝发布。
        @param cloud 借用回调期间有效的已配准点云，坐标为米。
        @param pose 同帧雷达光心在世界系下的位姿，必须已处理传感器外参。
        """
        with self.lock:
            if cloud.header.frame_id != self.frame or pose.header.frame_id != self.frame:
                rospy.logerr_throttle(LOG_INTERVAL_S, "Expected world-aligned cloud and sensor pose")
                return
            point = pose.pose.pose.position
            origin = np.array([point.x, point.y, point.z])
            try:
                points = decode_cloud(cloud)
                measured = self.detector.update(cloud.header.stamp.to_nsec(), points, origin)
            except (ValueError, RuntimeError, OverflowError, np.linalg.LinAlgError) as error:
                rospy.logerr_throttle(LOG_INTERVAL_S, str(error))
                return
            targets = [Target(id=key, center=Point(*value)) for key, value in measured.items()]
            self.publisher.publish(TargetArray(header=cloud.header, targets=targets))


if __name__ == "__main__":
    rospy.init_node("cloud_tracker")
    torch.set_num_threads(1)
    node = CloudTracker()
    rospy.spin()
