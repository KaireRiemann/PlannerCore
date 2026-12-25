#!/usr/bin/env python3
"""联合节点在独立 ROS master 上的端到端回归。"""

from queue import Queue
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Point, PoseStamped
from motion_planner.msg import PlannerStatus
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import PointCloud2
from sensor_msgs.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from std_srvs.srv import SetBool, Trigger


TIMEOUT_S = 6.0
POLL_S = 0.01
WORLD = "world"
BACKGROUND_M = (6.5, 0.5, 0.5)
OBSTACLE_M = (3.5, 0.5, 0.5)


class RuntimeTest(unittest.TestCase):
    def setUp(self):
        """@brief 建立测试输入和观测队列，等待唯一同步器及规划接口上线。"""
        self.has_trajectory = rospy.get_param("~has_trajectory", False)
        self.status = Queue()
        self.paths = Queue()
        self.reports = rospy.Subscriber("/planner/status", PlannerStatus, self.status.put)
        self.previews = rospy.Subscriber("/planner/preview", Path, self.paths.put)
        self.odom = rospy.Publisher("/Odometry", Odometry, queue_size=1)
        self.cloud = rospy.Publisher("/cloud_registered", PointCloud2, queue_size=1)
        self.goals = rospy.Publisher("/move_base_simple/goal", PoseStamped, queue_size=1)
        self.cancel = rospy.ServiceProxy("/planner/cancel", Trigger)
        self.pause = rospy.ServiceProxy("/planner/pause", SetBool)

        # 若联合运行重复启动建图节点，扫描或里程计将出现多重订阅。
        deadline_s = time.monotonic() + TIMEOUT_S
        inputs = (self.cloud, self.odom, self.goals)
        while not all(topic.get_num_connections() == 1 for topic in inputs):
            self.assertLess(time.monotonic(), deadline_s)
            time.sleep(POLL_S)
        self.cancel.wait_for_service(TIMEOUT_S)
        self.pause.wait_for_service(TIMEOUT_S)

    def wait_for(self, phase, revision, generation=None):
        """@brief 等待状态及相同报告时刻的路径，允许跨话题乱序。
        @param phase 期望的 ASCII 阶段。
        @param revision 期望的融合版本。
        @param generation 可选的任务世代，忽略过渡期旧结果。
        @return 匹配的完整报告，超时抛出测试失败。
        """
        deadline_s = time.monotonic() + TIMEOUT_S
        while True:
            self.assertLess(time.monotonic(), deadline_s)
            report = self.status.get(timeout=TIMEOUT_S)
            if report.phase != phase or report.map_revision != revision:
                continue
            if generation is None or report.generation == generation:
                break

        # 状态和路径以同一次 tick 的时间配对，失效时必须清掉锁存的旧路径。
        while True:
            self.assertLess(time.monotonic(), deadline_s)
            path = self.paths.get(timeout=TIMEOUT_S)
            if path.header.stamp == report.header.stamp:
                break
        # 新预览必须实际执行多段优化。任何失效状态都不能保留旧曲线或工作量。
        self.assertEqual(report.has_trajectory, self.has_trajectory and phase == "PREVIEW")
        if report.has_trajectory:
            self.assertGreater(report.pieces, 1)
            self.assertGreater(report.iterations, 0)
            self.assertGreater(report.factorizations, 0)
            self.assertGreater(len(path.poses), report.pieces)
            stamps = [pose.header.stamp for pose in path.poses]
            self.assertTrue(all(left < right for left, right in zip(stamps, stamps[1:])))
            self.assertAlmostEqual((stamps[-1] - stamps[0]).to_sec(), report.duration_s)
        else:
            self.assertEqual(report.pieces, 0)
            self.assertEqual(len(path.poses), 2 if phase == "PREVIEW" else 0)
        if path.poses:
            origin = path.poses[0].pose.position
            self.assertAlmostEqual(origin.x, 0.5)
            self.assertAlmostEqual(origin.y, 0.5)
            self.assertAlmostEqual(origin.z, 0.5)
            self.assertEqual(path.poses[-1].pose.position, Point(4.5, 0.5, 0.5))
        return report

    def scan(self, returns_m):
        """@brief 发送机体与光心重合的同戳观测。
        @param returns_m 世界系有效回波列表，单位 m。
        @return 供版本断言使用的原始 ROS 时间。
        """
        header = Header(stamp=rospy.Time.now(), frame_id=WORLD)
        odom = Odometry(header=header)
        odom.pose.pose.position = Point(0.5, 0.5, 0.5)
        odom.pose.pose.orientation.w = 1
        self.odom.publish(odom)
        self.cloud.publish(create_cloud_xyz32(header, returns_m))
        return header.stamp

    def goal(self, position_m, frame=WORLD):
        """@brief 向组合节点提交三维目标。
        @param position_m 目标参考点（m）。
        @param frame 声明的坐标系，用于检查错误坐标是否被拒收。
        """
        request = PoseStamped(header=Header(stamp=rospy.Time.now(), frame_id=frame))
        request.pose.position = position_m
        request.pose.orientation.w = 1
        self.goals.publish(request)

    def test_runtime(self):
        """@brief 验证单写、暂停恢复、抢占、命中、撤销和无新帧时的超时保护。"""
        self.wait_for("WAIT_INPUT", 0)
        stamp = self.scan([BACKGROUND_M] * 10)
        idle = self.wait_for("IDLE", 1)
        self.assertEqual(idle.map_stamp, stamp)
        self.assertEqual(idle.map_id, "integration")

        # 旧目标允许通过，错误坐标目标不能顶替它。
        self.goal(Point(4.5, 0.5, 0.5))
        self.wait_for("PREVIEW", 1, 1)
        self.goal(Point(), "wrong")
        self.assertTrue(self.pause(True).success)
        self.wait_for("PAUSED", 1, 2)
        self.assertTrue(self.pause(False).success)
        self.wait_for("PREVIEW", 1, 3)

        # 单次新命中虽未翻转饱和概率，旧预览仍须立即失效。
        self.scan([OBSTACLE_M])
        self.wait_for("BLOCKED", 2, 3)
        self.goal(Point(1.5, 3.5, 0.5))
        self.wait_for("UNVERIFIED", 2, 4)
        self.assertTrue(self.cancel().success)
        self.assertFalse(self.wait_for("IDLE", 2, 5).has_goal)

        # 无新帧时看门狗撤销预览。新输入到达后必须重新检查。
        self.scan([BACKGROUND_M] * 10)
        self.wait_for("IDLE", 3)
        self.goal(Point(4.5, 0.5, 0.5))
        self.wait_for("PREVIEW", 3, 6)
        self.wait_for("WAIT_INPUT", 3, 6)
        self.scan([OBSTACLE_M])
        self.wait_for("BLOCKED", 4, 6)


if __name__ == "__main__":
    rospy.init_node("motion_runtime_check")
    rostest.rosrun("motion_planner", "runtime_check", RuntimeTest)
