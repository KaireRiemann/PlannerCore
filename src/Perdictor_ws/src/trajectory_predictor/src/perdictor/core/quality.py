"""带检测可靠度和逐时域误差半径的物理残差预测，批量纯张量计算。"""
from dataclasses import dataclass
import math

import torch
from torch import Tensor, nn
from torch.nn import functional

from perdictor.core import evidence as feature
from perdictor.core.model import HIDDEN, HORIZON, SENSOR_STEP_S, XYZ, LATEST

VERSION = 1
QUANTILE = .90
MIN_RADIUS_M = .02
POSITION_FLOOR_M = .08
BASELINE_STD_S = .2
VELOCITY_SCALE_M_S = 2.
MAX_SPEED_M_S = 4.
SUPPORT_SCALE = 5.
REENTRY_WEIGHT = .45
MIN_SUPPORT = .1
MOTION_FEATURES = 2 * XYZ
SPARSE_POINTS = 6
DENSE_POINTS = 30
BINS = 3
FILTER_OPTIONS = 2


@dataclass(frozen=True)
class Estimate:
    displacement_m: Tensor
    radius_m: Tensor
    logit: Tensor

    def isValid(self) -> bool:
        """@brief 检查每个目标的位移、误差半径和可靠度分数。
        @return 三维输出及正半径均在有效数值域时为真。
        """
        shape = (len(self.logit), HORIZON)
        return (self.displacement_m.shape == (*shape, XYZ) and self.radius_m.shape == shape
                and self.logit.ndim == 1 and bool((self.radius_m > 0).all())
                and all(torch.isfinite(value).all() for value in (self.logit, self.radius_m, self.displacement_m)))


def support_bin(batch: Tensor) -> Tensor:
    """@brief 以当前实际入簇点数选择离线校准分组，不使用真值回波数。
    @param batch 当前及历史观测特征。
    @return 从稀疏到密集的整数分组索引。
    """
    count = batch[:, LATEST, feature.LOG_COUNT]
    return (count > math.log1p(SPARSE_POINTS)).long() + (count > math.log1p(DENSE_POINTS)).long()


def physics(batch: Tensor):
    """@brief 按观测方差、前景证据和重新出现状态做加权拟合，短历史向 IMM 速度收缩。
    @param batch 最近八槽质量特征，时间为相对当前的秒数，位置相对当前实测中心。
    @return 未来十二步相对位移（米）与历史残差、速度组成的运动编码。
    """
    valid = batch[..., feature.SEEN]
    variance = batch[..., feature.POSITION_STD].square().mean(dim=-1)
    support = torch.maximum(batch[..., feature.PATCH], batch[..., feature.SPARSE])
    confidence = MIN_SUPPORT + support * (1 - REENTRY_WEIGHT * batch[..., feature.RESTORED])
    weight = valid * confidence / (POSITION_FLOOR_M ** 2 + variance)
    weight = weight / weight.sum(1, keepdim=True).clamp_min(torch.finfo(batch.dtype).eps)
    times = batch[..., feature.TIME]
    relative = batch[..., feature.POSITION]
    mean_t = (weight * times).sum(1, keepdim=True)
    mean_p = (weight[..., None] * relative).sum(1, keepdim=True)

    # 短基线的两点差分易放大定位噪声，制动分支可降低遮挡恢复的速度偏差。
    centered = times - mean_t
    energy = (weight * centered.square()).sum(1, keepdim=True)
    gradient = ((weight * centered)[..., None] * (relative - mean_p)).sum(1)
    prior = batch[:, LATEST, feature.IMM_SPEED]
    velocity_sigma = batch[:, LATEST, feature.VELOCITY_STD].mean(dim=-1, keepdim=True)
    prior = prior / (1 + (velocity_sigma / VELOCITY_SCALE_M_S).square())
    speed = (gradient + BASELINE_STD_S ** 2 * prior) / (energy + BASELINE_STD_S ** 2)
    speed = speed / (speed.norm(dim=1, keepdim=True) / MAX_SPEED_M_S).clamp_min(1.)
    intercept = mean_p - mean_t[..., None] * speed[:, None]
    residual = (relative - intercept - times[..., None] * speed[:, None]) * valid[..., None]
    steps = batch.new_tensor(range(1, HORIZON + 1)) * SENSOR_STEP_S
    baseline = intercept + steps[None, :, None] * speed[:, None]
    return baseline, torch.cat((residual, speed[:, None].expand_as(residual)), dim=-1)


class QualityNet(nn.Module):
    def __init__(self):
        """@brief 共享时序编码，独立学习门控修正、前景质量与三维误差分位数。"""
        super().__init__()
        self.recurrent = nn.GRU(feature.WIDTH + MOTION_FEATURES, HIDDEN, batch_first=True)
        self.correction = nn.Linear(HIDDEN, HORIZON * XYZ)
        self.gate = nn.Linear(HIDDEN, HORIZON)
        self.radius = nn.Linear(HIDDEN, HORIZON)
        self.reliability = nn.Sequential(nn.Linear(HIDDEN + feature.WIDTH, HIDDEN), nn.SiLU(), nn.Linear(HIDDEN, 1))
        self.register_buffer("scale", torch.ones(FILTER_OPTIONS, BINS, HORIZON))
        self.register_buffer("threshold", torch.tensor(0.))

    def forward(self, batch: Tensor) -> Estimate:
        """@brief 单次并行预测，返回未校准半径供训练和独立校准使用。
        @param batch 有当前实测锚点的批量历史，世界系。
        @return 相对位移、正的逐步半径和匹配质量 logit。
        """
        baseline, motion = physics(batch)
        normalized = batch.clone()
        normalized[..., feature.LOG_COUNT] = batch[..., feature.LOG_COUNT] / SUPPORT_SCALE
        normalized[..., feature.VELOCITY] = batch[..., feature.VELOCITY] / VELOCITY_SCALE_M_S
        normalized[..., feature.IMM_SPEED] = batch[..., feature.IMM_SPEED] / VELOCITY_SCALE_M_S
        _, hidden = self.recurrent(torch.cat((normalized, motion), dim=-1))
        code = hidden[LATEST]

        # 可靠度与尺度头不向轨迹主干反传，避免负类稀少和分位数损失干扰中心预测。
        displacement = baseline + self.gate(code).sigmoid()[..., None] * self.correction(code).reshape_as(baseline)
        radius = MIN_RADIUS_M + functional.softplus(self.radius(code.detach()))
        logit = self.reliability(torch.cat((code.detach(), normalized[:, LATEST]), dim=1)).squeeze(-1)
        return Estimate(displacement, radius, logit)

    def predict(self, batch: Tensor, screen: bool) -> Estimate:
        """@brief 按部署筛选策略取独立校准集上估计的误差尺度。
        @param batch 当前有效目标的历史批次。
        @param screen 是否启用低可靠度抑制，决定校准样本集。
        @return 世界系相对位移和校准后的逐时域三维距离半径，单位米。
        """
        output = self(batch)
        radius = output.radius_m * self.scale[int(screen), support_bin(batch)]
        return Estimate(output.displacement_m, radius, output.logit)


CENTER_WIDTH = 32
MAX_SHIFT_M = .35
RELIABILITY_HEAD = 1


class CenterNet(nn.Module):
    def __init__(self):
        """@brief 对当前中心的有界修正与点簇归属判别共用独立小型时序编码。"""
        super().__init__()
        self.recurrent = nn.GRU(feature.WIDTH, CENTER_WIDTH, batch_first=True)
        self.center = nn.Linear(CENTER_WIDTH, XYZ)
        self.support = nn.Sequential(nn.Linear(CENTER_WIDTH + feature.WIDTH, CENTER_WIDTH), nn.SiLU(),
                                     nn.Linear(CENTER_WIDTH, RELIABILITY_HEAD))
        self.register_buffer("threshold", torch.tensor(0.))

    def forward(self, batch: Tensor):
        """@brief 用因果前端历史估计本次实测的偏心量，不改变滤波状态或未来位置锚点。
        @param batch 相对当前实测的八槽历史，不含任何仿真标签。
        @return 模长受限的世界系位置修正（米）及点簇前景 logit。
        """
        normalized = batch.clone()
        normalized[..., feature.LOG_COUNT] = batch[..., feature.LOG_COUNT] / SUPPORT_SCALE
        _, hidden = self.recurrent(normalized)
        code = hidden[LATEST]
        shift = self.center(code)
        correction = shift / (shift.norm(dim=1, keepdim=True) / MAX_SHIFT_M).clamp_min(1.)
        score = self.support(torch.cat((code.detach(), normalized[:, LATEST]), dim=1))
        return correction, score.squeeze(-1)
