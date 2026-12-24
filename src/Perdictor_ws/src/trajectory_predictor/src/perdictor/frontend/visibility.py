"""从历史光心对当前端点作球面重投影，不访问地图、不遍历射线。"""
from dataclasses import dataclass
import math

import numpy as np
import torch
from torch.nn import functional

from perdictor.core.tracking import NS_PER_S
from perdictor.frontend.endpoints import Endpoints
from perdictor.frontend.types import X, Y, Z, XYZ, PLANAR

MAX_PIXELS = 16000000
NEIGHBOR_RADIUS = 1
KERNEL = 2 * NEIGHBOR_RADIUS + 1


@dataclass(frozen=True)
class Visibility:
    frames: int = 30
    horizon_s: float = 3.
    columns: int = 520
    margin_m: float = .35
    votes: int = 3
    use_consistency: bool = True
    cell_m: float = .06
    grow_m: float = .55
    support: int = 7
    min_returns: int = 2
    min_share: float = .25
    padding_m: float = 2.

    def isValid(self) -> bool:
        """@brief 约束深度缓存大小和投票范围。
        @return 参数有限、像素分辨率和时间窗合法时为真。
        """
        if not all(type(value) is int for value in (self.frames, self.columns, self.votes, self.support, self.min_returns)):
            return False
        if not all(type(value) in (int, float) and np.isfinite(value) and value > 0
                   for value in (self.margin_m, self.horizon_s, self.cell_m, self.grow_m, self.min_share, self.padding_m)):
            return False
        return (type(self.use_consistency) is bool and 1 <= self.votes <= self.frames
                and 0 < self.min_returns <= self.support and self.min_share <= 1
                and self.columns >= 2 * KERNEL and self.columns % 2 == 0
                and self.frames * self.columns ** 2 // 2 <= MAX_PIXELS)


class DepthRing:
    def __init__(self, cfg: Visibility, device: str):
        """@brief 分配单写者球面深度环，历史帧之间不共享像素。
        @param cfg 有效的时空采样参数。
        @param device 执行归约和重投影的设备，cpu 或 cuda。
        """
        if not cfg.isValid():
            raise ValueError("Invalid visibility window")
        self.cfg = cfg
        self.rows = cfg.columns // 2
        self.scale = cfg.columns / (2 * math.pi)
        self.depth = torch.empty((cfg.frames, self.rows * cfg.columns), device=device)
        self.origins = torch.empty((cfg.frames, XYZ), device=device)
        self.times = torch.empty(cfg.frames, dtype=torch.long, device=device)
        self.count = 0

    def clear(self):
        """@brief 使所有已写槽失效，下一帧无先验，允许重用显存。"""
        self.count = 0

    def pixels(self, offsets: torch.Tensor) -> torch.Tensor:
        """@brief 将世界轴对齐的方向投影到等角格，方位角周期延拓，极点夹紧。
        @param offsets 相对各自历史光心的向量（米），末维为 XYZ。
        @return 设备上一维像素索引，保留所有前导维度。
        """
        azimuth = torch.atan2(offsets[..., Y], offsets[..., X])
        elevation = torch.atan2(offsets[..., Z], offsets[..., PLANAR].norm(dim=-1))
        column = ((azimuth + math.pi) * self.scale).long() % self.cfg.columns
        row = ((elevation + math.pi / 2) * self.scale).long().clamp(0, self.rows - 1)
        return row * self.cfg.columns + column

    def remember(self, stamp_ns: int, offsets: torch.Tensor, origin: torch.Tensor):
        """@brief 对同方向取最近深度，邻域中只要有更近遮挡就不为该方向投前景票。
        @param stamp_ns 当前帧采样纳秒。
        @param offsets 非空回波相对当前雷达的位置（米），只读。
        @param origin 当前世界系光心（米）。
        """
        slot = self.count % self.cfg.frames
        image = self.depth[slot]
        image.fill_(math.inf)
        image.scatter_reduce_(0, self.pixels(offsets), offsets.norm(dim=-1), reduce="amin")

        # 负深度最大池化等价于取最近返回，空邻域保持无穷并在投票时显式排除。
        negative = -image.view(1, self.rows, self.cfg.columns)
        wrapped = functional.pad(negative, (NEIGHBOR_RADIUS, NEIGHBOR_RADIUS), mode="circular")
        pooled = functional.max_pool2d(wrapped, KERNEL, stride=1, padding=(NEIGHBOR_RADIUS, 0))
        image.copy_(-pooled.flatten())
        self.origins[slot].copy_(origin)
        self.times[slot] = stamp_ns
        self.count += 1


class DepthHistory(DepthRing):
    def __init__(self, cfg: Visibility, device: str, radius_m: float):
        """@brief 为规则前端额外分配背景端点缓存。
        @param cfg 已校验的时空配置。
        @param device 执行设备。
        @param radius_m 光心附近检测半径（米）。
        """
        super().__init__(cfg, device)
        self.radius_m = radius_m
        self.endpoints = Endpoints(radius_m + cfg.padding_m, cfg.cell_m, device)

    def clear(self):
        """@brief 同步失效所有历史深度及滚动端点，不保留跨场景状态。"""
        super().clear()
        self.endpoints.clear()

    def votes(self, stamp_ns: int, current: torch.Tensor) -> torch.Tensor:
        """@brief 重投影当前点，历史无回波、被遮挡和过期帧均不能作为前景证据。
        @param stamp_ns 当前采样纳秒。
        @param current 已配准的世界系候选点（米）。
        @return 每个候选点的多视角投票通过掩码。
        """
        size = min(self.count, self.cfg.frames)
        if size < self.cfg.votes or not len(current):
            return torch.zeros(len(current), dtype=torch.bool, device=current.device)

        # 上游已将各帧旋转和平移到世界系。对齐世界轴的球面图仅需减去各自光心。
        delta = current[None, :, :] - self.origins[:size, None, :]
        historical = self.depth[:size].gather(1, self.pixels(delta))
        distance = delta.norm(dim=-1)
        fresh = stamp_ns - self.times[:size] <= round(self.cfg.horizon_s * NS_PER_S)
        visible = torch.isfinite(historical) & fresh[:, None] & (distance > 0)
        closer = visible & (historical > distance + self.cfg.margin_m)
        return closer.sum(dim=0) >= self.cfg.votes

    @torch.inference_mode()
    def foreground(self, stamp_ns: int, points_m: np.ndarray, sensor_m: np.ndarray,
                   priors_m: np.ndarray) -> np.ndarray:
        """@brief 检验当前端点是否进入过去可见的空间，已确认轨迹允许补入新表面。
        @param stamp_ns 单调递增的采样时刻（纳秒）。
        @param points_m 已去畸变且配准的世界系点云（米）。
        @param sensor_m 同刻雷达光心（世界系米）。
        @param priors_m 同刻由历史轨迹外推的世界系中心（米），空时不补点。
        @return 独立的世界系前景数组，证据不足时为空。
        """
        device = self.depth.device
        points = torch.as_tensor(points_m, device=device, dtype=self.depth.dtype)
        origin = torch.as_tensor(sensor_m, device=device, dtype=self.depth.dtype)
        offsets = points - origin
        ranges = offsets.norm(dim=-1)
        valid = ranges > 0
        current = points[valid & (ranges <= self.radius_m)]
        self.endpoints.move(sensor_m)

        # 先排除近期稳定表面，减少角度边界漏采产生的误报及投影计算量。
        cells = torch.floor(current / self.cfg.cell_m).long()
        keys = self.endpoints.indices(cells)
        unseen = self.endpoints.until_ns[keys] < stamp_ns
        candidates = current[unseen]
        selected = self.votes(stamp_ns, candidates)
        if self.cfg.use_consistency and len(priors_m):
            prior = torch.as_tensor(priors_m, device=device, dtype=current.dtype)
            selected |= torch.cdist(candidates, prior).amin(1) < self.cfg.grow_m

        # 尚未判为前景的端点短期保留。当前图绝不参与当前帧投票。
        mask = unseen.clone()
        mask[unseen] = selected
        expiry_ns = stamp_ns + round(self.cfg.horizon_s * NS_PER_S)
        self.endpoints.record(cells[~mask], expiry_ns)
        observed = offsets[valid]
        if len(observed):
            self.remember(stamp_ns, observed, origin)
        return candidates[selected].cpu().numpy().astype(np.float64)
