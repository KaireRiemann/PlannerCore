"""世界系有限射线首交点。场景与预测器完全隔离。"""
from dataclasses import dataclass
from typing import List

import numpy as np

from perdictor.simulation.scene import ORIGIN_M, Obstacle, X, Z

ROOM_HALF_M = np.array([7., 7., 2.])
BEAMS = 12000
MIN_ELEVATION_DEG = -30.
MAX_ELEVATION_DEG = 30.
GOLDEN_ANGLE = np.pi * (3 - np.sqrt(5.))
PARALLEL = 1e-12


@dataclass(frozen=True)
class ReturnFrame:
    points_m: np.ndarray
    counts: dict


def slab(origin: np.ndarray, rays: np.ndarray, half: np.ndarray):
    """@brief 对齐坐标轴的盒或高度区间求交，平行且在外部时区间为空。
    @param origin 雷达相对物体中心的米制坐标。
    @param rays 每行一个射线位移（米）。
    @param half 各轴半长（米）。
    @return 每条射线进入和退出的无量纲参数，进入大于退出表示无交集。
    """
    parallel = np.abs(rays) < PARALLEL
    divisor = np.where(parallel, 1., rays)
    lower = (-half - origin) / divisor
    upper = (half - origin) / divisor
    outside = parallel & (np.abs(origin) > half)
    start = np.where(parallel, -np.inf, np.minimum(lower, upper))
    end = np.where(parallel, np.inf, np.maximum(lower, upper))
    return np.where(outside, np.inf, start).max(axis=1), end.min(axis=1)


def radial(origin: np.ndarray, rays: np.ndarray, radius_m: float):
    """@brief 求圆柱横截面或球的二次方程，轴向平行时单独处理。
    @param origin 雷达相对目标的二维或三维位置（米）。
    @param rays 相同维度的射线位移（米）。
    @param radius_m 圆或球半径（米）。
    @return 参数区间，空区间不产生回波。
    """
    energy = np.square(rays).sum(axis=1)
    projection = (origin * rays).sum(axis=1)
    offset = origin @ origin - radius_m ** 2
    discriminant = projection ** 2 - energy * offset
    root = np.sqrt(np.maximum(discriminant, 0.))
    parallel = energy < PARALLEL ** 2
    divisor = np.where(parallel, 1., energy)
    start = np.where(parallel, -np.inf, (-projection - root) / divisor)
    end = np.where(parallel, np.inf, (-projection + root) / divisor)
    invalid = (discriminant < 0) | (parallel & (offset > 0))
    return np.where(invalid, np.inf, start), end


def entry(obstacle: Obstacle, frame: int, rays: np.ndarray, sensor_m: np.ndarray) -> np.ndarray:
    """@brief 计算雷达位于目标外部时的第一交点，圆柱包含两端盖。
    @param obstacle 已验证目标。
    @param frame 动态段的采样序号。
    @param rays 从雷达到背景回波的三维位移（米）。
    @param sensor_m 同刻世界系光心（米）。
    @return 无量纲首交参数，无有效交点时取正无穷以便最近面归约。
    """
    origin = sensor_m - obstacle.centers_m[frame]
    half = obstacle.half_m
    if obstacle.shape == "box":
        start, end = slab(origin, rays, half)
    elif obstacle.shape == "sphere":
        start, end = radial(origin, rays, half[X])
    else:
        start, end = radial(origin[:Z], rays[:, :Z], half[X])
        bottom, top = slab(origin[Z:], rays[:, Z:], half[Z:])
        start = np.maximum(start, bottom)
        end = np.minimum(end, top)
    return np.where((start > 0) & (start <= end), start, np.inf)


def render(background_m: np.ndarray, objects: List[Obstacle],
           frame: int, sensor_m: np.ndarray = ORIGIN_M) -> ReturnFrame:
    """@brief 每束只保留背景与所有目标中最近表面，禁止叠加被遮挡的点。
    @param background_m 该时刻世界系原始回波（米）。
    @param objects 当前同时存在的目标，预热阶段为空。
    @param frame 动态段帧号，预热时不查询轨迹。
    @param sensor_m 背景回波采样时的世界系光心（米）。
    @return 新的世界系点云及每个目标实际截获的射线数，保留零回波目标。
    """
    rays = background_m - sensor_m
    fractions = np.ones(len(rays))
    owner = np.zeros(len(rays), dtype=int)
    for obstacle in objects:
        candidate = entry(obstacle, frame, rays, sensor_m)
        nearer = candidate < fractions
        fractions[nearer] = candidate[nearer]
        owner[nearer] = obstacle.identity
    counts = {obj.identity: int(np.count_nonzero(owner == obj.identity)) for obj in objects}
    return ReturnFrame(sensor_m + rays * fractions[:, None], counts)


def arena(index: int, sensor_m: np.ndarray = ORIGIN_M, yaw_rad: float = 0.) -> np.ndarray:
    """@brief 生成给定视点的理想全周扫描，沿黄金角逐束改变方位，仰角正弦均匀。
    @param index 当前环境帧号，每帧改变扫描方向。
    @param sensor_m 室内光心世界坐标（米）。
    @param yaw_rad 绕世界竖轴的航向（弧度）。
    @return 与室内六面墙体的首交世界位置（米），无测距噪声。
    """
    samples = np.arange(BEAMS)
    azimuth = GOLDEN_ANGLE * (samples + index * BEAMS) + yaw_rad
    low = np.sin(np.deg2rad(MIN_ELEVATION_DEG))
    high = np.sin(np.deg2rad(MAX_ELEVATION_DEG))
    vertical = low + (high - low) * (samples + .5) / BEAMS
    planar = np.sqrt(1 - vertical ** 2)
    rays = np.column_stack((planar * np.cos(azimuth), planar * np.sin(azimuth), vertical))
    _, end = slab(sensor_m - ORIGIN_M, rays, ROOM_HALF_M)
    return sensor_m + rays * end[:, None]
