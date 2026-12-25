"""按多个水平速度假设累积弱回波，所有特征锚定在当前实测端点。"""
from collections import deque
from dataclasses import dataclass
import math

import numpy as np
from scipy.spatial import cKDTree
import torch
from torch import Tensor, nn

from perdictor.core.tracking import NS_PER_S
from perdictor.frontend.types import XYZ, Z

VERSION = 1
DIRECTIONS = 8
SPEEDS_M_S = (1., 2.5)
WINDOW = 5
HORIZON_S = .55
MIN_SCORE = .0006
MAX_HISTORY_POINTS = 192
MAX_QUERY = 512
ALIGN_SCALE_M = .25
RADIUS_M = 2.
NEIGHBORS = 12
LOCAL_FEATURES = 4
HISTORY_FEATURES = 3
SUMMARY_FEATURES = 3
POINT_FEATURES = 2
WIDTH = 48
EPS = 1e-6


@dataclass(frozen=True)
class Scan:
    stamp_ns: int
    surface: cKDTree
    points_m: Tensor
    confidence: Tensor

    def isValid(self) -> bool:
        """@brief 验证单帧历史的时间戳和逐点分数布局。
        @return 世界系非空表面与候选索引对齐时为真，允许无候选。
        """
        return (self.stamp_ns > 0 and self.surface.n > 0
                and self.points_m.shape == (len(self.confidence), XYZ))


class SparseNet(nn.Module):
    def __init__(self):
        """@brief 同时读取未补偿基线和最佳运动补偿后的时序证据。"""
        super().__init__()
        features = POINT_FEATURES + LOCAL_FEATURES * NEIGHBORS + HISTORY_FEATURES * WINDOW + SUMMARY_FEATURES
        self.layers = nn.Sequential(
            nn.Linear(features, WIDTH), nn.SiLU(),
            nn.Linear(WIDTH, WIDTH), nn.SiLU(),
            nn.Linear(WIDTH, 1),
        )

    def forward(self, features: Tensor) -> Tensor:
        """@brief 对当前帧候选点并行打分，调用者负责阈值和空间关联。
        @param features 与当前点一一对应的历史几何与速度证据。
        @return 同序一维前景 logits，无候选时返回空向量。
        """
        return self.layers(features).squeeze(-1)


def velocities(device: str) -> Tensor:
    """@brief 构造静止及各个水平方向的候选运动。
    @param device 当前帧设备名。
    @return 首行为静止的三维世界系速度矩阵，单位米每秒。
    """
    modes = [(0., 0., 0.)]
    for speed in SPEEDS_M_S:
        for index in range(DIRECTIONS):
            angle = math.tau * index / DIRECTIONS
            modes.append((speed * math.cos(angle), speed * math.sin(angle), 0.))
    return torch.tensor(modes, device=device, dtype=torch.float32)


class Accumulator:
    def __init__(self, device: str, extent_m: float):
        """@brief 分配单路雷达的有界历史，按输入扫描时刻推进。
        @param device 推理或训练设备。
        @param extent_m 前景点最大量程，正米数。
        """
        self.history = deque(maxlen=WINDOW)
        self.velocities = velocities(device)
        self.extent_m = extent_m

    def align(self, anchors: Tensor, stamp_ns: int) -> Tensor:
        """@brief 对每个速度回推当前点，累积补偿后相邻历史点，每帧最多贡献一票。
        @param anchors 当前世界系候选点，米，按显存预算分块。
        @param stamp_ns 当前采样时间，纳秒。
        @return 每个候选的静止累积分数、最佳累积分数和最佳单帧支持。
        """
        total = anchors.new_zeros((len(anchors), len(self.velocities)))
        peak = torch.zeros_like(total)
        for scan in self.history:
            if not len(scan.points_m):
                continue
            elapsed_s = (stamp_ns - scan.stamp_ns) / NS_PER_S
            targets = anchors[:, None, :] - self.velocities * elapsed_s
            distances = torch.cdist(targets.flatten(0, 1), scan.points_m)
            kernel = (1 - distances / ALIGN_SCALE_M).clamp_min_(0)
            support = (kernel * scan.confidence).amax(dim=1).reshape_as(total)
            total += support
            peak = torch.maximum(peak, support)
        static, *_ = total.unbind(dim=1)
        return torch.stack((static, total.amax(dim=1), peak.amax(dim=1)), dim=1)

    def context(self, scan: Scan, points: Tensor, ranges: Tensor, scores: Tensor, indices: Tensor) -> Tensor:
        """@brief 提取更大范围的邻域结构与未补偿的历史表面距离。
        @param scan 本帧表面索引，尚未写入历史。
        @param points 世界系完整点云，米。
        @param ranges 点到当前光心的距离，米。
        @param scores 本帧 PatchNet 前景分数。
        @param indices 候选行号，允许为空。
        @return 当前及历史环境特征，缺失的历史帧显式标为不可见。
        """
        anchors = points[indices]
        query = anchors.cpu().numpy()
        _, nearest = scan.surface.query(query, k=NEIGHBORS + 1, distance_upper_bound=RADIUS_M)
        neighbors = torch.as_tensor(nearest[:, 1:], device=points.device)
        absent = neighbors == len(points)
        neighbors = neighbors.clamp_max(len(points) - 1)
        delta = points[neighbors] - anchors[:, None, :]
        radial = ranges[neighbors] - ranges[indices, None]
        local = torch.stack((delta.norm(dim=-1), delta[..., Z].abs(), radial, scores[neighbors]), dim=-1)
        local[absent] = RADIUS_M

        # 近邻距离刻画背景复现，第三维是可用性，未观测与新出现的目标分别编码。
        surface = np.zeros((len(query), WINDOW, HISTORY_FEATURES), dtype=np.float32)
        for slot, past in enumerate(reversed(self.history)):
            distances, _ = past.surface.query(query, k=[1, NEIGHBORS], distance_upper_bound=RADIUS_M)
            surface[:, slot] = np.column_stack((np.minimum(distances, RADIUS_M), np.ones(len(query))))
        point = torch.stack((ranges[indices] / self.extent_m, torch.log(scores[indices] + EPS)), dim=1)
        past_features = torch.as_tensor(surface, device=points.device)
        return torch.cat((point, local.flatten(1), past_features.flatten(1)), dim=1)

    @torch.no_grad()
    def encode(self, stamp_ns: int, points: Tensor, origin: Tensor, scores: Tensor):
        """@brief 先读历史再插入当前非空点云，时间倒退时拒绝推进。
        @param stamp_ns 严格递增的扫描时刻，纳秒。
        @param points 当前世界系点，米，调用者在调用期间保持只读。
        @param origin 同一参考系的雷达光心，米。
        @param scores 当前帧逐点分类分数。
        @return 候选索引和对应的网络输入，不生成没有实测点的候选。
        """
        if not len(points) or stamp_ns <= 0 or (self.history and stamp_ns <= self.history[-1].stamp_ns):
            raise ValueError("Expected increasing nonempty scans")
        while self.history and stamp_ns - self.history[0].stamp_ns > HORIZON_S * NS_PER_S:
            self.history.popleft()

        # 历史只保存有界的高分回波用于运动补偿，静态距离仍使用完整扫描。
        ranges = (points - origin).norm(dim=1)
        indices = torch.where((scores >= MIN_SCORE) & (ranges <= self.extent_m))[0]
        count = min(MAX_HISTORY_POINTS, len(indices))
        confidence, order = scores[indices].topk(count)
        scan = Scan(stamp_ns, cKDTree(points.cpu().numpy(), copy_data=True),
                    points[indices[order]], confidence.sqrt())
        context = self.context(scan, points, ranges, scores, indices)
        aligned = [self.align(chunk, stamp_ns) for chunk in points[indices].split(MAX_QUERY)]
        self.history.append(scan)
        return indices, torch.cat((context, torch.cat(aligned)), dim=1)
