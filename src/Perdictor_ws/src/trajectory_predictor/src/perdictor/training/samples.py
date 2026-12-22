"""解析运动生成带缺测的三维历史。所有分区独立采样整条轨迹。"""

import torch
from torch import Tensor

from perdictor.core.model import HISTORY, HORIZON, SENSOR_STEP_S, XYZ, History, Samples

SCENARIOS = ("steady", "turn", "brake", "accelerate", "reverse", "stationary")
SEED = 1729
TRAIN_COUNT = 18000
EVAL_COUNT = 3000
MIN_INTERVAL = 0.8
MAX_INTERVAL = 1.2
MISS_RATE = 0.18
MAX_NOISE_M = 0.09
MAX_SPEED_M_S = 3.5
MAX_VERTICAL_M_S = 0.8
MAX_TURN_RAD_S = 2.4
MIN_TURN_RAD_S = 0.5
MAX_ACCEL_M_S2 = 2.5
EVENT_START_S = -0.45
EVENT_END_S = 0.65
STOP_DURATION_S = 0.35


def motion(times_s: Tensor, scenario: str, generator: torch.Generator) -> Tensor:
    """@brief 生成目标在重力对齐坐标系内的连续运动，起停采用有限加速度。
    @param times_s 每条样本相对末次观测的采样时刻（秒）。
    @param scenario 运动类型，未知名称拒绝生成。
    @param[in,out] generator 当前分区的独立随机序列。
    @return 无测量噪声的三维位置（米）。
    """
    if scenario not in SCENARIOS:
        raise ValueError(scenario)
    # 水平朝向均匀分布，垂向速度单独采样。
    uniform = lambda low, high: torch.empty(len(times_s), 1).uniform_(low, high, generator=generator)
    heading = uniform(-torch.pi, torch.pi)
    speed = uniform(0., MAX_SPEED_M_S)
    vertical = uniform(-MAX_VERTICAL_M_S, MAX_VERTICAL_M_S)
    forward_s = times_s
    lateral_s = torch.zeros_like(times_s)

    # 事件时刻跨越历史和未来，保留无法从历史确定的突变样本。
    if scenario == "turn":
        omega = uniform(MIN_TURN_RAD_S, MAX_TURN_RAD_S) * uniform(-1., 1.).sign()
        omega = torch.where(omega == 0, MIN_TURN_RAD_S, omega)
        forward_s = torch.sin(omega * times_s) / omega
        lateral_s = (1 - torch.cos(omega * times_s)) / omega
    elif scenario in ("brake", "reverse"):
        elapsed = (times_s - uniform(EVENT_START_S, EVENT_END_S)).clamp_min(0)
        ramp = elapsed.clamp_max(STOP_DURATION_S)
        lost_s = ramp.square() / (2 * STOP_DURATION_S) + (elapsed - ramp)
        forward_s = times_s - (2 if scenario == "reverse" else 1) * lost_s
    elif scenario == "stationary":
        forward_s = torch.zeros_like(times_s)

    # 转到世界系，并将末次采样附近的运动表示为局部米制位置。
    forward_m = speed * forward_s
    if scenario == "accelerate":
        forward_m += uniform(0., MAX_ACCEL_M_S2) * times_s.square() / 2
    side_m = speed * lateral_s
    east = heading.cos() * forward_m - heading.sin() * side_m
    north = heading.sin() * forward_m + heading.cos() * side_m
    return torch.stack((east, north, vertical * forward_s), dim=-1)


def synthetic(seed: int, count: int) -> Samples:
    """@brief 独立合成等量六种场景，随机丢失、时间抖动及位置噪声仅作用于历史。
    @param seed 分区种子。
    @param count 总样本数，须为场景数的正整倍数。
    @return 历史及从下一步开始的无噪声未来标签。
    """
    if count <= 0 or count % len(SCENARIOS):
        raise ValueError("Unbalanced simulation")
    generator = torch.Generator().manual_seed(seed)
    intervals = torch.empty(count, HISTORY).uniform_(MIN_INTERVAL, MAX_INTERVAL, generator=generator)
    past_s = intervals.cumsum(1) * SENSOR_STEP_S
    past_s = past_s - past_s[:, -1:]
    ahead_s = torch.arange(1, HORIZON + 1) * SENSOR_STEP_S
    times = torch.cat((past_s, ahead_s.expand(count, -1)), dim=1)
    sections = times.chunk(len(SCENARIOS))
    clean = torch.cat([motion(section, name, generator) for name, section in zip(SCENARIOS, sections)])

    # 最新时刻总有回波；缺测时间槽不向模型提供隐藏的真值。
    seen = torch.rand(count, HISTORY, generator=generator) > MISS_RATE
    seen[:, -1] = True
    seen[seen.sum(1) < 2, 0] = True
    noise_m = torch.rand(count, 1, 1, generator=generator) * MAX_NOISE_M
    jitter = torch.randn(count, HISTORY, XYZ, generator=generator) * noise_m
    measured = (clean[:, :HISTORY] + jitter) * seen.unsqueeze(-1)
    return Samples(History(measured, past_s, seen), clean[:, HISTORY:], SENSOR_STEP_S)
