"""ROS 隔离场景的输入和可视化。真值标记仅用于观察及独立的上限对照。"""
from pathlib import Path
from typing import List

import numpy as np
import rosbag
from perdictor.simulation.flight import FOREST_CYCLE, View
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

from perdictor.io.ros import decode_cloud
from perdictor.simulation.scene import ORIGIN_M, WARMUP, SENSOR_STEP_S, Obstacle

SHAPE_TYPES = {"box": Marker.CUBE, "sphere": Marker.SPHERE, "cylinder": Marker.CYLINDER}
TRUTH = (.24, .67, 1., .58)
OBSERVED = (1., .63, .14, 1.)
IDEAL = (.15, .95, .54, 1.)
COAST = (1., .21, .42, 1.)
LINE_WIDTH_M = .055
POINT_SIZE_M = .18


def scans(path: Path) -> List[np.ndarray]:
    """@brief 加载森林初始静止段，同戳核对传感器原点和世界坐标。
    @param path MID-360 仿真包路径。
    @return 按采样顺序排列的背景点云（米），缺帧或雷达移动时抛异常。
    """
    frames = []
    with rosbag.Bag(str(path)) as source:
        poses = {msg.header.stamp: msg.pose.pose.position for _, msg, _ in source.read_messages(topics=["/Odometry"])}
        for _, cloud, _ in source.read_messages(topics=["/cloud_registered"]):
            point = poses[cloud.header.stamp]
            if cloud.header.frame_id != "world" or not np.allclose([point.x, point.y, point.z], ORIGIN_M):
                raise ValueError("Expected static world-frame scans at the scene origin")
            frames.append(decode_cloud(cloud))
            if len(frames) == WARMUP:
                return frames
    raise ValueError("Incomplete static forest cycle")


def flight_scans(path: Path) -> List[View]:
    """@brief 提取无旋转的 MID-360 往返飞行背景，要求每帧位姿完全同步。
    @param path 森林仿真录包。
    @return 预热与一个闭合周期（世界系米），坐标、航向、周期错误时抛异常。
    """
    frames = []
    previous = None
    with rosbag.Bag(str(path)) as source:
        poses = {msg.header.stamp: msg for _, msg, _ in source.read_messages(topics=["/Odometry"])}
        for _, cloud, _ in source.read_messages(topics=["/cloud_registered"]):
            stamp = cloud.header.stamp
            pose = poses[stamp]
            if pose.header.frame_id != "world" or cloud.header.frame_id != "world":
                raise ValueError("Expected world coordinates")
            if previous is not None and not np.isclose((stamp - previous).to_sec(), SENSOR_STEP_S):
                raise ValueError("Irregular scan clock")
            previous = stamp

            # 本轨迹不含姿态旋转，禁止对其他录包隐式丢弃姿态。
            rotation = pose.pose.pose.orientation
            if not np.allclose([rotation.x, rotation.y, rotation.z, rotation.w], [0., 0., 0., 1.]):
                raise ValueError("Unexpected sensor rotation")
            point = pose.pose.pose.position
            view = View(np.array([point.x, point.y, point.z]), 0., decode_cloud(cloud))
            if not view.isValid():
                raise ValueError("Invalid flight view")
            frames.append(view)
            if len(frames) == WARMUP + FOREST_CYCLE:
                if not np.allclose(view.origin_m, frames[WARMUP - 1].origin_m):
                    raise ValueError("Open flight loop")
                return frames
    raise ValueError("Incomplete flight")


def markers(header, objects: List[Obstacle], frame: int, responses: dict) -> MarkerArray:
    """@brief 同戳显示真值几何体、两路预测和缺测位置，逐帧清除过期轨迹。
    @param header 当前世界系点云消息头。
    @param objects 当前真值实体，预热时为空。
    @param frame 动态采样帧号。
    @param responses 当帧两路预测消息。
    @return 可直接发布的标记数组，尺寸单位米。
    """
    items = [Marker(header=header, action=Marker.DELETEALL)]
    for body in objects:
        marker = Marker(header=header, ns="truth", id=body.identity, type=SHAPE_TYPES[body.shape])
        marker.pose.position = Point(*body.centers_m[frame])
        marker.pose.orientation.w = 1.
        marker.scale.x, marker.scale.y, marker.scale.z = 2 * body.half_m
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = TRUTH
        items.append(marker)

    # 预测中心只取本次响应，禁止将失联估计当作当前测量。
    for name, result in responses.items():
        for item in result.predictions:
            line = Marker(header=header, ns=name, id=item.id, type=Marker.LINE_STRIP)
            line.pose.orientation.w = 1.
            line.scale.x = LINE_WIDTH_M
            line.points = [item.observed, *item.future]
            line.color.r, line.color.g, line.color.b, line.color.a = IDEAL if name == "oracle" else OBSERVED
            items.append(line)
    for item in responses["mapping"].coasts:
        dot = Marker(header=header, ns="coast", id=item.id, type=Marker.SPHERE)
        dot.pose.position = item.estimated
        dot.pose.orientation.w = 1.
        dot.scale.x = dot.scale.y = dot.scale.z = POINT_SIZE_M
        dot.color.r, dot.color.g, dot.color.b, dot.color.a = COAST
        items.append(dot)
    return MarkerArray(markers=items)
