"""单目标三维时序预测。批次、采样时间、坐标轴依次排列。"""
from dataclasses import dataclass

import torch
from torch import Tensor, nn

HISTORY = 8
HORIZON = 12
XYZ = 3
LATEST = -1
HIDDEN = 48
# 相对位置、匀速拟合残差、拟合速度各三维，另含相对时间和有效位。
FEATURES = 3 * XYZ + 2
MODES = ("cv", "direct", "residual")
SENSOR_STEP_S = 0.1
PEDESTRIAN_STEP_S = 0.4


@dataclass(frozen=True)
class History:
    """单一参考系。时间相对本批各目标的最新观测，缺失位置必须有限。"""
    points_m: Tensor
    times_s: Tensor
    seen: Tensor

    def isValid(self) -> bool:
        """@brief 校验等长批次及严格递增的时间轴，禁止在缺少锚点时外推。
        @return 每条历史至少两次有效观测且末帧为零时刻时返回真。
        """
        if self.points_m.ndim != 3 or self.points_m.shape[1:] != (HISTORY, XYZ):
            return False
        if self.times_s.shape != self.points_m.shape[:2] or self.seen.shape != self.times_s.shape:
            return False
        if self.seen.dtype != torch.bool or not len(self.seen):
            return False
        if not torch.isfinite(self.points_m).all() or not torch.isfinite(self.times_s).all():
            return False

        # 缺测也有独立的时间槽，不能将未观测点当作静止。
        valid_times = (self.times_s.diff() > 0).all() and (self.times_s[:, LATEST] == 0).all()
        return bool(valid_times and self.seen[:, LATEST].all() and (self.seen.sum(1) >= 2).all())


@dataclass(frozen=True)
class Samples:
    history: History
    future_m: Tensor
    step_s: float

    def to(self, device: str) -> "Samples":
        """@brief 一次性搬移整个分区，避免每次迭代都从主机复制。
        @param device PyTorch 设备名称。
        @return 对应设备上的只读分区，同设备可共享张量。
        """
        source = self.history
        history = History(source.points_m.to(device), source.times_s.to(device), source.seen.to(device))
        return Samples(history, self.future_m.to(device), self.step_s)

    def isValid(self) -> bool:
        """@brief 验证监督目标与输入的数量和时间方向。
        @return 有效样本返回真。
        """
        shape = (len(self.history.points_m), HORIZON, XYZ)
        return (self.history.isValid() and self.future_m.shape == shape
                and bool(torch.isfinite(self.future_m).all()) and self.step_s > 0)


@dataclass(frozen=True)
class Encoding:
    features: Tensor
    anchor_m: Tensor
    baseline_m: Tensor

    def isValid(self) -> bool:
        """@brief 检查编码与未来轨迹是否同批且有限。
        @return 维度或数值异常时返回假。
        """
        size = len(self.features)
        if self.anchor_m.shape != (size, 1, XYZ) or self.baseline_m.shape != (size, HORIZON, XYZ):
            return False
        values = (self.features, self.anchor_m, self.baseline_m)
        return self.features.shape == (size, HISTORY, FEATURES) and all(
            torch.isfinite(value).all() for value in values
        )


def encode(history: History, step_s: float) -> Encoding:
    """@brief 仅对有效历史做三维最小二乘匀速拟合。无状态，可重入。
    @param history 目标位置（米）及相对观测时刻（秒）。
    @param step_s 未来等距采样步长（秒），首个预测在一个步长后。
    @return 新编码；非法时间或退化拟合抛出 ValueError。
    """
    if not history.isValid() or step_s not in (SENSOR_STEP_S, PEDESTRIAN_STEP_S):
        raise ValueError("Invalid history or prediction step")

    # 消去世界平移。拟合截距可减轻最后一次观测的抖动。
    times = history.times_s.unsqueeze(-1)
    valid = history.seen.unsqueeze(-1)
    count = valid.sum(1, keepdim=True)
    anchor = history.points_m[:, LATEST:, :]
    relative = history.points_m - anchor
    mean_t = (times * valid).sum(1, keepdim=True) / count
    mean_p = (relative * valid).sum(1, keepdim=True) / count
    centered = (times - mean_t) * valid
    energy = centered.square().sum(1, keepdim=True)
    if (energy <= torch.finfo(times.dtype).eps).any():
        raise ValueError("Insufficient temporal baseline")
    speed = (centered * (relative - mean_p)).sum(1, keepdim=True) / energy
    intercept = mean_p - mean_t * speed

    # 保留观测偏差、真实间隔和缺测掩码；两种网络看到相同的物理特征。
    errors = relative - intercept - times * speed
    features = torch.cat((relative * valid, errors * valid, speed.expand_as(relative),
                          times, valid.to(times.dtype)), dim=-1)
    offsets = torch.arange(1, HORIZON + 1, device=times.device, dtype=times.dtype) * step_s
    baseline = anchor + intercept + offsets.view(1, HORIZON, 1) * speed
    result = Encoding(features, anchor, baseline)
    if not result.isValid():
        raise ValueError("Nonfinite trajectory encoding")
    return result


class Forecast(nn.Module):
    def __init__(self, mode: str):
        """@brief 创建同宽度直接或残差网络，纯匀速模式没有可训练参数。
        @param mode cv、direct 或 residual；未知模式拒绝构造。训练期单写。
        """
        super().__init__()
        if mode not in MODES:
            raise ValueError("Unknown predictor")
        self.mode = mode
        self.epoch = None
        self.validation_m = None
        if mode != "cv":
            self.recurrent = nn.GRU(FEATURES, HIDDEN, batch_first=True)
            self.head = nn.Linear(HIDDEN, HORIZON * XYZ)

    def forward(self, features: Tensor, anchor_m: Tensor, baseline_m: Tensor) -> Tensor:
        """@brief 单次输出整段轨迹，避免使用未来真值递推。
        @param features 经 encode 校验的批量历史特征。
        @param anchor_m 最新观测位置（米）。
        @param baseline_m 匀速预测（米）。
        @return 同坐标系下的未来位置（米），形状为批量 × 预测步数 × 三维。
        """
        if self.mode == "cv":
            return baseline_m
        _, hidden = self.recurrent(features)
        correction = self.head(hidden[LATEST]).reshape_as(baseline_m)
        reference = baseline_m if self.mode == "residual" else anchor_m
        return reference + correction
