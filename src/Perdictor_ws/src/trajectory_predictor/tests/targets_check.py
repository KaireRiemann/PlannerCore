#!/usr/bin/env python3
import time
import unittest
from queue import Queue

import rospy
import rostest
from geometry_msgs.msg import Point
from std_msgs.msg import Header
from trajectory_predictor.msg import PredictionArray, Target, TargetArray

TIMEOUT_S = 10
STEP_S = 0.1
OBSERVATIONS = 4


class Targets(unittest.TestCase):
    def test_targets(self):
        """@brief 外部目标源在空帧、变序和时间戳异常后仍返回对应编号的预测。"""
        received = Queue()
        subscriber = rospy.Subscriber("/trajectory_predictor/predictions", PredictionArray, received.put)
        publisher = rospy.Publisher("/tracked_targets", TargetArray, queue_size=1)
        deadline = time.monotonic() + TIMEOUT_S
        while not subscriber.get_num_connections() or not publisher.get_num_connections():
            self.assertLess(time.monotonic(), deadline)
            rospy.sleep(STEP_S)

        # 并行提交两个外部编号，交换输入顺序以排除按数组位置关联。
        centers = {13: Point(1., 0., 3.), 25: Point(2., 3., 4.)}
        targets = [Target(key, point) for key, point in centers.items()]
        for index in range(1, OBSERVATIONS + 1):
            header = Header(stamp=rospy.Time.from_sec(index * STEP_S), frame_id="world")
            targets.reverse()
            publisher.publish(TargetArray(header=header, targets=targets))
            response = received.get(timeout=TIMEOUT_S)
            self.assertEqual(response.header.stamp, header.stamp)
            self.assertEqual({item.id: item.observed for item in response.predictions}, centers)
        for item in response.predictions:
            self.assertEqual(item.method, "direct")

        # 重复输入不得刷新轨迹，下一次有效的空批次只能为空。
        publisher.publish(TargetArray(header=header, targets=targets))
        rospy.sleep(STEP_S)
        header.stamp = rospy.Time.from_sec((OBSERVATIONS + 1) * STEP_S)
        publisher.publish(TargetArray(header=header, targets=[]))
        self.assertFalse(received.get(timeout=TIMEOUT_S).predictions)


if __name__ == "__main__":
    rospy.init_node("targets_check")
    rostest.rosrun("trajectory_predictor", "predictor_targets", Targets)
