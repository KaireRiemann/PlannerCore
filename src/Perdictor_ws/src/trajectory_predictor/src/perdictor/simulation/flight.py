"""独立于感知器的飞行测试轨迹。"""
from dataclasses import dataclass, replace
from typing import List

import numpy as np

from perdictor.simulation.scene import FULL_TURN, LENGTH, ORIGIN_M, WARMUP, X, Y, Z, XYZ, Obstacle

# 森林录包第 10 至 57 帧为一次闭合往返，采样周期与合成场景一致。
FOREST_CYCLE = 48
FOREST_MIDPOINT_M = 2.75
AMPLITUDE_M = np.array([.7, 2., .45])
YAW_SWING_RAD = np.pi / 3


@dataclass(frozen=True)
class View:
    origin_m: np.ndarray
    yaw_rad: float
    points_m: np.ndarray

    def isValid(self) -> bool:
        """@brief 检查世界系光心、航向和背景回波。
        @return 三维布局正确且输入有限时返回真。
        """
        return (self.origin_m.shape == (XYZ,) and self.points_m.shape[1:] == (XYZ,)
                and np.isfinite(self.origin_m).all() and np.isfinite(self.yaw_rad)
                and np.isfinite(self.points_m).all())


def airborne(index: int) -> View:
    """@brief 生成室内平滑侧移、升降及偏航，背景回波待生成。
    @param index 含预热的从零开始的帧号。
    @return 同一时刻世界系雷达视点，平移单位米。
    """
    angle = FULL_TURN * index / (LENGTH + WARMUP)
    position = ORIGIN_M + AMPLITUDE_M * [np.sin(2 * angle), np.sin(angle), np.cos(angle)]
    return View(position, YAW_SWING_RAD * np.cos(angle), np.empty((0, XYZ)))


def beside_route(objects: List[Obstacle]) -> List[Obstacle]:
    """@brief 将原通道旋转至森林航线侧方，避免光心穿入动态实体。
    @param objects 原世界系轨迹（米）。
    @return 绕竖轴旋转负九十度再平移的实体副本，盒子半轴同步交换。
    """
    result = []
    for body in objects:
        centers = body.centers_m.copy()
        centers[:, X] = FOREST_MIDPOINT_M + body.centers_m[:, Y]
        centers[:, Y] = -body.centers_m[:, X]
        result.append(replace(body, centers_m=centers, half_m=body.half_m[[Y, X, Z]]))
    return result
