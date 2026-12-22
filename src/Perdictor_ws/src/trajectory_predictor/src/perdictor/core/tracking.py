"""基于近期真实穿越和当前命中的候选提取。仅维护局部短时状态。"""
from collections import deque
from dataclasses import dataclass
from typing import Dict

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial import cKDTree
from scipy.sparse.csgraph import connected_components

from perdictor.core.model import HISTORY, XYZ, SENSOR_STEP_S

NS_PER_S = 1_000_000_000
Positions = Dict[int, np.ndarray]


@dataclass(frozen=True)
class Tracking:
    resolution_m: float = 0.25
    free_frames: int = 6
    minimum_clear: int = 2
    minimum_cells: int = 3
    association_speed_m_s: float = 4.0
    max_gap_s: float = 0.4
    network_observations: int = 4

    def isValid(self) -> bool:
        """@brief 检查时空门限和跨帧支持数。
        @return 无效尺度、帧数或超出模型历史长度时返回假。
        """
        scales = (self.resolution_m, self.association_speed_m_s, self.max_gap_s)
        counts = (self.minimum_cells, self.minimum_clear, self.free_frames, self.network_observations)
        if not all(type(value) is int and value > 0 for value in counts):
            return False
        if not all(type(value) in (float, int) and np.isfinite(value) and value > 0 for value in scales):
            return False
        return self.minimum_clear <= self.free_frames and 2 <= self.network_observations <= HISTORY


def keys(points_m: np.ndarray, resolution_m: float) -> np.ndarray:
    """@brief 对齐 Mapping 的世界格坐标，负坐标也向下取整。
    @param points_m 同一坐标系的 N×3 格心（米）。
    @param resolution_m 与地图相同的粗格边长（米）。
    @return 每格完整三维整数的无损字节键，不持有 ROS 缓存。
    """
    coords = np.ascontiguousarray(np.floor(points_m / resolution_m), dtype=np.int64)
    return coords.view(np.dtype((np.void, coords.dtype.itemsize * XYZ))).reshape(-1)


def clusters(points_m: np.ndarray, config: Tracking) -> np.ndarray:
    """@brief 在候选格心上按三维 26 连通提取质心，保留独立的垂直运动。
    @param points_m 通过近期自由证据筛选的格心（米）。
    @param config 已验证的跟踪配置。
    @return 每个足够大连通分量的质心（米），无候选时返回空矩阵。
    """
    if len(points_m) < config.minimum_cells:
        return np.empty((0, XYZ))
    # 选取角相邻与跨两格距离的中点，容纳 float32 格心误差。
    radius_m = (np.sqrt(XYZ) + 2) * config.resolution_m / 2
    tree = cKDTree(points_m)
    edges = tree.sparse_distance_matrix(tree, radius_m, output_type="coo_matrix")
    count, labels = connected_components(edges, directed=False)
    sizes = np.bincount(labels)
    sums = np.zeros((count, XYZ))
    np.add.at(sums, labels, points_m)
    return (sums / sizes[:, None])[sizes >= config.minimum_cells]


class Associator:
    def __init__(self, config: Tracking):
        """@brief 创建单写者候选关联器，所有输入必须处于相同世界系。
        @param config 已通过合法性校验的配置。
        """
        self.config = config
        self.clears = deque(maxlen=config.free_frames)
        self.previous = {}
        self.next_id = 1

    def update(self, stamp_ns: int, hits_m: np.ndarray, clear_m: np.ndarray) -> Positions:
        """@brief 与此前独立观测比较，再用一对一距离分配保留编号。
        @param stamp_ns 已严格递增的同帧采样时间（纳秒）。
        @param hits_m 当前命中格心（米），即使局部概率仍空闲也参与。
        @param clear_m 当前有效穿越格心（米），不参与本次候选筛选。
        @return 仅当前可见候选的编号和质心，缺测不虚构观测。
        """
        # 掉帧或长间隔后过期自由证据不能作为进入新区域的依据。
        maximum_s = self.config.free_frames * SENSOR_STEP_S
        hit_keys = keys(hits_m, self.config.resolution_m)
        votes = np.zeros(len(hits_m), dtype=int)
        for time_ns, prior in self.clears:
            if (stamp_ns - time_ns) / NS_PER_S <= maximum_s:
                votes += np.isin(hit_keys, prior, assume_unique=True)
        self.clears.append((stamp_ns, keys(clear_m, self.config.resolution_m)))

        # 已追踪目标停下后可以不再具有历史自由票，保留其最近邻域支持。
        self.previous = {key: (time_ns, point) for key, (time_ns, point) in self.previous.items()
                         if (stamp_ns - time_ns) / NS_PER_S <= self.config.max_gap_s}
        candidates = votes >= self.config.minimum_clear
        if self.previous and len(hits_m):
            old = [position for _, position in self.previous.values()]
            distances, _ = cKDTree(old).query(hits_m)
            candidates |= distances <= np.sqrt(XYZ) * self.config.resolution_m

        centers = clusters(hits_m[candidates], self.config)
        return self.assign(stamp_ns, centers)

    def assign(self, stamp_ns: int, centers_m: np.ndarray) -> Positions:
        """@brief 优先最大化有效匹配数量，再最小化位移；单写者调用。
        @param stamp_ns 本次观测时刻（纳秒）。
        @param centers_m 各候选中心（世界系米）。
        @return 仅包含当前目标的唯一编号映射，过远目标分配新编号。
        """
        if not len(centers_m):
            return {}
        matched = {}
        if self.previous:
            ids = list(self.previous)
            elapsed_s = np.array([(stamp_ns - time_ns) / NS_PER_S
                                  for time_ns, _ in self.previous.values()])
            old = np.stack([position for _, position in self.previous.values()])
            distances = np.linalg.norm(old[:, None, :] - centers_m[None, :, :], axis=-1)
            limits = self.config.resolution_m + self.config.association_speed_m_s * elapsed_s
            allowed = distances <= limits[:, None]
            penalty = (min(distances.shape) + 1) * limits.max()
            rows, columns = linear_sum_assignment(np.where(allowed, distances, penalty))
            matched = {col: ids[row] for row, col in zip(rows, columns) if allowed[row, col]}

        # 明确分配新 ID，失联轨迹仅用于短时重关联。
        current = {}
        for index, position in enumerate(centers_m):
            if index not in matched:
                matched[index] = self.next_id
                self.next_id += 1
            target_id = matched[index]
            current[target_id] = position
            self.previous[target_id] = (stamp_ns, position)
        return current
