"""可重放的三维横穿、摆动和停顿折返，坐标单位为米。"""
from dataclasses import dataclass
from typing import List

import numpy as np

from perdictor.core.model import HORIZON, SENSOR_STEP_S, XYZ

X, Y, Z = range(XYZ)
ORIGIN_M = np.array([0., 0., 2.])
SHAPES = ("box", "cylinder", "sphere")
MOTIONS = ("cross", "swerve", "restart", "wander")
LANES_M = (2.1, 3.9, 5.7)
DEPTH_JITTER_M = .12
SWAY_M = .22
HEAVE_M = .28
SPAN_M = (2.8, 3.8)
BODY_RADIUS_M = (.28, .43)
HALF_HEIGHT_M = (.52, .84)
WARMUP = 10
EVALUATION_FRAMES = 60
LENGTH = EVALUATION_FRAMES + HORIZON
PERIOD_S = (4.5, 7.)
BRAKE_FRACTION = (.33, .45)
RESUME_FRACTION = (.55, .67)
SWERVE_CYCLES = (.85, 1.35)
FULL_TURN = 2 * np.pi
SWERVE_SCALE = .65
COMMAND_DURATION_S = (.3, 1.1)
MAX_ACCEL_M_S2 = 3.5
MAX_SPEED_M_S = 2.6
WANDER_LIMIT_M = 3.6
BALANCED_RUNS = len(SHAPES) * len(MOTIONS)


@dataclass(frozen=True)
class Obstacle:
    identity: int
    shape: str
    motion: str
    half_m: np.ndarray
    centers_m: np.ndarray

    def isValid(self) -> bool:
        """@brief 检查世界系轨迹及三种几何体的轴对称约束。
        @return 全部半轴为有限正数、时间轴长度匹配、形状合法时返回真。
        """
        if self.identity <= 0 or self.shape not in SHAPES or self.motion not in MOTIONS:
            return False
        if self.half_m.shape != (XYZ,) or self.centers_m.shape != (LENGTH, XYZ):
            return False
        if not np.isfinite(self.centers_m).all() or not np.isfinite(self.half_m).all() or min(self.half_m) <= 0:
            return False
        if self.shape == "sphere":
            return bool(np.all(self.half_m == self.half_m[X]))
        return self.shape == "box" or self.half_m[X] == self.half_m[Y]


def motion_phase(kind: str, rng: np.random.Generator) -> np.ndarray:
    """@brief 生成归一化横向行程，停顿时三个方向共享冻结的相位。
    @param kind 运动名称。
    @param[in,out] rng 本场景独立随机流。
    @return 从零开始的均匀时间轴上的有向横移比例，非法类型抛异常。
    """
    progress = np.linspace(0., 1., LENGTH)
    if kind == "cross":
        return 2 * progress - 1
    if kind == "swerve":
        phase = rng.uniform(0., FULL_TURN)
        return np.sin(phase + FULL_TURN * rng.uniform(*SWERVE_CYCLES) * progress)
    if kind != "restart":
        raise ValueError(kind)

    # 半余弦减速到零，停住后反向启动，首尾速度连续。
    brake = rng.uniform(*BRAKE_FRACTION)
    resume = rng.uniform(*RESUME_FRACTION)
    leg = np.minimum(progress / brake, (1 - progress) / (1 - resume)).clip(0., 1.)
    return -np.cos(np.pi * leg)


def wander(rng: np.random.Generator) -> np.ndarray:
    """@brief 随机改变期望速度，限制加速度并在靠近边界时提前制动。
    @param[in,out] rng 每个目标独立消费的随机指令流。
    @return 横向位置序列（米），未来控制指令不发送至预测器。
    """
    points = np.empty(LENGTH)
    position_m = rng.uniform(-WANDER_LIMIT_M / 2, WANDER_LIMIT_M / 2)
    velocity_m_s = rng.uniform(-MAX_SPEED_M_S, MAX_SPEED_M_S)
    change_at = 0
    increment = MAX_ACCEL_M_S2 * SENSOR_STEP_S
    for index in range(LENGTH):
        points[index] = position_m
        if index >= change_at:
            target = rng.uniform(-MAX_SPEED_M_S, MAX_SPEED_M_S)
            change_at = index + round(rng.uniform(*COMMAND_DURATION_S) / SENSOR_STEP_S)

        # 限速曲线保留一帧反应距离，避免触墙瞬时翻转速度。
        remaining_m = WANDER_LIMIT_M - abs(position_m) - MAX_SPEED_M_S * SENSOR_STEP_S
        limit = np.sqrt(2 * MAX_ACCEL_M_S2 * max(0., remaining_m))
        desired = min(target, limit) if position_m > 0 else max(target, -limit)
        velocity_m_s += np.clip(desired - velocity_m_s, -increment, increment)
        position_m += velocity_m_s * SENSOR_STEP_S
    return points


def trajectory(depth_m: float, motion: str, rng: np.random.Generator) -> np.ndarray:
    """@brief 生成独立随机速度、相位及高度的三维轨迹，深度通道隔开实体。
    @param depth_m 标称世界 X 坐标（米）。
    @param motion 横穿、变向、停顿折返或随机控制。
    @param[in,out] rng 仅在生成真值时消费的随机流。
    @return 每行一个世界中心，时间步长为模型的传感器周期。
    """
    phase = None if motion == "wander" else motion_phase(motion, rng)
    extent_m = rng.uniform(*SPAN_M)
    if motion == "restart":
        # 缩短折返路程以保持有限速度。
        extent_m /= 2
    if motion == "swerve":
        extent_m *= SWERVE_SCALE
    lateral_m = wander(rng) if phase is None else rng.choice([-1., 1.]) * extent_m * phase

    # 匀速横穿为对照组，其余目标附加周期性高度和纵深变化。
    base_m = depth_m + rng.uniform(-DEPTH_JITTER_M, DEPTH_JITTER_M)
    height_m = ORIGIN_M[Z] + rng.uniform(-HEAVE_M, HEAVE_M)
    centers = np.column_stack((np.full(LENGTH, base_m), lateral_m, np.full(LENGTH, height_m)))
    if motion != "cross":
        seconds = np.arange(LENGTH) * SENSOR_STEP_S
        if motion == "restart":
            seconds = phase * rng.uniform(*PERIOD_S) / 2
        angle = FULL_TURN * seconds / rng.uniform(*PERIOD_S) + rng.uniform(0., FULL_TURN)
        centers[:, X] += SWAY_M * np.sin(angle)
        centers[:, Z] += HEAVE_M * np.cos(angle)
    return centers


def generate(seed: int, episode: int) -> List[Obstacle]:
    """@brief 使用独立场景种子构造三个同时运动的障碍物。
    @param seed 非负实验种子。
    @param episode 从零开始的场景序号，每十二场平衡全部形状、动作和通道组合。
    @return 以通道编号排序的完整真值，非法参数或几何形状拒绝输出。
    """
    rng = np.random.default_rng([seed, episode])
    objects = []
    for lane, depth in enumerate(LANES_M):
        shape = SHAPES[(lane + episode) % len(SHAPES)]
        motion = MOTIONS[(lane + episode // len(SHAPES)) % len(MOTIONS)]
        radius = rng.uniform(*BODY_RADIUS_M)
        half = np.full(XYZ, radius)
        if shape != "sphere":
            half[Z] = rng.uniform(*HALF_HEIGHT_M)
        if shape == "box":
            half[Y] = rng.uniform(*BODY_RADIUS_M)
        obstacle = Obstacle(lane + 1, shape, motion, half, trajectory(depth, motion, rng))
        if not obstacle.isValid():
            raise ValueError("Malformed obstacle")
        objects.append(obstacle)
    return objects
