"""多尺度深度变化与局部点簇的逐点分类。只消费当前帧及过去的观测。"""
import numpy as np
import torch
from scipy.spatial import cKDTree
from torch import nn, Tensor

from perdictor.core.tracking import NS_PER_S
from perdictor.frontend.types import Z, PLANAR
from perdictor.frontend.visibility import DepthRing

NEIGHBORS = 8
BANDS_S = (.3, 1., 3.)
STATS_PER_BAND = 5
TEMPORAL_WIDTH = len(BANDS_S) * STATS_PER_BAND
GEOMETRY_WIDTH = 3
WIDTH = 48
VERSION = 1
NEAR_M = .10
FAR_M = .35
PATCH_M = .40


class PatchNet(nn.Module):
    def __init__(self):
        """@brief 构造局部邻域统计的二分类器，输出未标定的前景对数几率。"""
        super().__init__()
        features = 2 * TEMPORAL_WIDTH + GEOMETRY_WIDTH * NEIGHBORS
        self.layers = nn.Sequential(
            nn.Linear(features, WIDTH), nn.SiLU(),
            nn.Linear(WIDTH, WIDTH), nn.SiLU(),
            nn.Linear(WIDTH, 1),
        )

    def forward(self, features: Tensor) -> Tensor:
        """@brief 批量独立评价本帧各回波，网络自身不保存时间状态。
        @param features 每行一个当前点与其局部邻域的历史支持统计。
        @return 同序一维分类分数，正值支持前景。
        """
        return self.layers(features).squeeze(-1)


def temporal(history: DepthRing, stamp_ns: int, points: Tensor) -> Tensor:
    """@brief 统计每个点在近期、中期和远期历史视点下的深度关系。
    @param history 同一雷达历史环，只读取当前扫描之前的部分。
    @param stamp_ns 当前采样时刻（纳秒）。
    @param points 世界系点（米），设备须与历史相同。
    @return 各时间带的覆盖、遮挡、同面、前景和强前景证据。
    """
    size = min(history.count, history.cfg.frames)
    if not size:
        return points.new_zeros((len(points), TEMPORAL_WIDTH))
    delta = points[None, :, :] - history.origins[:size, None, :]
    depth = history.depth[:size].gather(1, history.pixels(delta))
    distance = delta.norm(dim=-1)
    residual = depth - distance
    valid = torch.isfinite(depth) & (distance > 0)
    age_s = (stamp_ns - history.times[:size]).float() / NS_PER_S

    # 缺少测量的方向只影响覆盖，没有正负运动票。时间分带保留遮挡关系的变化。
    evidence = torch.stack((valid, valid & (residual < -NEAR_M), valid & (residual.abs() <= NEAR_M),
                            valid & (residual > NEAR_M), valid & (residual > FAR_M)), dim=-1)
    edges = age_s.new_tensor((0., *BANDS_S))
    bands = (age_s > edges[:-1, None]) & (age_s <= edges[1:, None])
    weights = bands.float() / bands.sum(dim=1, keepdim=True).clamp_min(1)
    stats = weights @ evidence.float().flatten(1)
    return stats.reshape(len(BANDS_S), len(points), STATS_PER_BAND).transpose(0, 1).flatten(1)


@torch.no_grad()
def encode_patch(history: DepthRing, stamp_ns: int, points_m: np.ndarray, sensor_m: np.ndarray) -> Tensor:
    """@brief 编码同一时刻的近邻几何和多帧深度变化，随后写入深度图。
    @param[in,out] history 单写者的深度缓存，调用一次推进一帧。
    @param stamp_ns 递增的采样纳秒。
    @param points_m 过滤零距离后的非空世界系端点（米）。
    @param sensor_m 雷达光心（世界系米）。
    @return 同序特征张量，训练与在线部署共享编码，不含绝对坐标。
    """
    device = history.depth.device
    points = torch.as_tensor(points_m, dtype=torch.float32, device=device)
    origin = torch.as_tensor(sensor_m, dtype=points.dtype, device=device)
    relative = points - origin
    values = temporal(history, stamp_ns, points)

    # 排除查询点自身。孤点缺失的邻居不贡献时间证据。
    tree = cKDTree(points_m)
    _, indices = tree.query(points_m, k=NEIGHBORS + 1, distance_upper_bound=PATCH_M)
    neighbors = torch.as_tensor(indices[:, 1:], device=device)
    present = neighbors < len(points)
    neighbors = neighbors.clamp_max(len(points) - 1)
    differences = points[neighbors] - points[:, None, :]
    radial = (relative.norm(dim=-1)[neighbors] - relative.norm(dim=-1)[:, None]).abs()
    geometry = torch.stack((differences[..., PLANAR].norm(dim=-1),
                            differences[..., Z].abs(), radial), dim=-1)
    geometry = torch.where(present[..., None], geometry / PATCH_M, 1.)
    pooled = (values[neighbors] * present[..., None]).sum(dim=1) / NEIGHBORS

    history.remember(stamp_ns, relative, origin)
    return torch.cat((values, pooled, geometry.flatten(1)), dim=1)
