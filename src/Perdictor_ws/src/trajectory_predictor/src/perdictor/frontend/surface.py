"""世界系点云的批量端点查询，无射线遍历或地图依赖。"""
import math

import numpy as np
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree
import torch

from perdictor.frontend.types import Settings, XYZ, Z


class Surface:
    def __init__(self, settings: Settings, device: str):
        """@brief 建立只记录表面端点的布尔栅格，初始阶段需静态场景。
        @param settings 通过校验的米制配置。
        @param device cpu 或 cuda，状态由单写者持有。
        """
        self.cfg = settings
        self.side = math.ceil(2 * settings.extent_m / settings.cell_m)
        self.reference = torch.zeros(self.side ** XYZ, dtype=torch.bool, device=device)
        self.stride = torch.tensor([self.side ** 2, self.side, 1], device=device)
        offsets = torch.arange(-1, 2, device=device)
        self.neighbors = torch.cartesian_prod(offsets, offsets, offsets)
        self.count = 0

    def clear(self):
        """@brief 清空旧参考表面，下一段重新预热，不保留跨地图状态。"""
        self.reference.zero_()
        self.count = 0

    @torch.inference_mode()
    def foreground(self, points_m: np.ndarray) -> np.ndarray:
        """@brief 在设备上校准和筛选当前端点，空帧不推进校准计数。
        @param points_m 已配准的有限 XYZ 点，世界系米，借用至本次调用返回。
        @return 独立的前景点集，校准时为空，参考立方体外的点不参与。
        """
        cfg = self.cfg
        points = torch.as_tensor(points_m, dtype=torch.float32, device=self.reference.device)
        points = points[(points.abs() < cfg.extent_m).all(dim=1)]
        if not len(points):
            return np.empty((0, XYZ))
        cells = torch.floor((points + cfg.extent_m) / cfg.cell_m).long().clamp_max(self.side - 1)

        # 只在预热期膨胀一格以容忍端点采样变化，之后冻结，防止停顿目标被吸收。
        if self.count < cfg.background_frames:
            neighbors = (cells[:, None, :] + self.neighbors).clamp(0, self.side - 1)
            keys = (neighbors * self.stride).sum(dim=-1)
            self.reference.index_fill_(0, keys.flatten(), True)
            self.count += 1
            return np.empty((0, XYZ))
        keys = (cells * self.stride).sum(dim=-1)
        return points[~self.reference[keys]].cpu().numpy().astype(np.float64)


def cluster_indices(points_m: np.ndarray, cfg: Settings) -> list:
    """@brief 先将端点压缩到细格再建邻接图，垂直稀疏时适度压缩高度。
    @param points_m 本帧前景点，世界系米。
    @param cfg 有效配置。
    @return 有限尺度簇在原始点集中的索引，保留强弱证据的逐点对应。
    """
    if not len(points_m):
        return []
    scaled = points_m.copy()
    scaled[:, Z] *= cfg.height_scale
    cells, inverse = np.unique(np.floor(scaled / cfg.cell_m), axis=0, return_inverse=True)
    tree = cKDTree(cells * cfg.cell_m)
    edges = tree.sparse_distance_matrix(tree, cfg.link_m, output_type="coo_matrix")
    _, labels = connected_components(edges, directed=False)
    membership = labels[inverse.reshape(-1)]
    order = np.argsort(membership)
    boundaries = np.cumsum(np.bincount(membership))[:-1]

    # 拒绝大面积新表面，聚类降采样不影响几何拟合的实际点数和位置。
    limits = np.array([cfg.max_width_m, cfg.max_width_m, cfg.max_height_m])
    groups = np.split(order, boundaries)
    return [group for group in groups if (np.ptp(points_m[group], axis=0) <= limits).all()]


def clusters(points_m: np.ndarray, cfg: Settings) -> list:
    """@brief 将几何聚类结果还原为世界系原始回波。
    @param points_m 当前帧前景（米）。
    @param cfg 已校验的联通尺度。
    @return 每个有效簇的坐标副本，含弱簇。
    """
    return [points_m[group] for group in cluster_indices(points_m, cfg)]
