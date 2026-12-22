"""基于近期真实穿越和当前命中的候选提取。仅维护局部短时状态。"""
from collections import deque
from dataclasses import dataclass
from typing import Dict, Optional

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
    minimum_clear: int = 3
    minimum_cells: int = 3
    association_speed_m_s: float = 4.0
    max_gap_s: float = 0.5
    network_observations: int = 4
    background_radius_cells: float = 1.5
    background_lag_s: float = 2 * SENSOR_STEP_S
    recovery_cells: int = 2
    velocity_frames: int = 4

    def isValid(self) -> bool:
        """@brief 检查时空门限和跨帧支持数。
        @return 无效尺度、帧数或超出模型历史长度时返回假。
        """
        scales = (self.resolution_m, self.association_speed_m_s, self.max_gap_s,
                  self.background_radius_cells, self.background_lag_s)
        counts = (self.minimum_cells, self.minimum_clear, self.free_frames,
                  self.network_observations, self.recovery_cells, self.velocity_frames)
        if not all(type(value) is int and value > 0 for value in counts):
            return False
        if not all(type(value) in (float, int) and np.isfinite(value) and value > 0 for value in scales):
            return False
        if self.recovery_cells > self.minimum_cells or not 2 <= self.velocity_frames <= HISTORY:
            return False
        if self.background_lag_s >= self.free_frames * SENSOR_STEP_S:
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


@dataclass(frozen=True)
class ObservationPoint:
    stamp_ns: int
    center_m: np.ndarray


class Track:
    def __init__(self, size: int):
        """@brief 创建有限真实观测序列，外推和缺测不能写入。
        @param size 保留的观测次数上限。
        """
        self.points = deque(maxlen=size)

    def last(self) -> ObservationPoint:
        """@brief 获取末次真实中心，仅读取至少已有一次观测的轨迹。
        @return 只读借用的末次观测。
        """
        return self.points[-1]

    def project(self, stamp_ns: int, speed_limit_m_s: float) -> np.ndarray:
        """@brief 用相对真实时间拟合局部速度，限制抖动产生的异常外推。
        @param stamp_ns 当前关联时刻（纳秒），不得早于末次测量。
        @param speed_limit_m_s 关联用速度界（米每秒）。
        @return 世界系预测中心（米），单次测量保持位置。
        """
        last = self.last()
        if len(self.points) < 2:
            return last.center_m
        # 平移到末次采样再转秒，避免大纪元时间戳损失精度。
        offsets = np.array([(pt.stamp_ns - last.stamp_ns) / NS_PER_S for pt in self.points])
        centered = offsets - offsets.mean()
        positions = np.stack([pt.center_m for pt in self.points])
        energy = centered @ centered
        if energy <= 0:
            raise ValueError("Repeated track timestamp")
        speed = centered @ positions / energy
        scale = max(1., np.linalg.norm(speed) / speed_limit_m_s)
        return last.center_m + speed / scale * ((stamp_ns - last.stamp_ns) / NS_PER_S)


def components(points_m: np.ndarray, resolution_m: float) -> np.ndarray:
    """@brief 计算三维 26 连通分量，允许小簇参与第二阶段的续跟。
    @param points_m 已筛选的非空世界格心（米）。
    @param resolution_m 粗格边长（米）。
    @return 与各输入格心对应的分量编号。
    """
    radius_m = (np.sqrt(XYZ) + 2) * resolution_m / 2
    tree = cKDTree(points_m)
    edges = tree.sparse_distance_matrix(tree, radius_m, output_type="coo_matrix")
    return connected_components(edges, directed=False)[1]


@dataclass(frozen=True)
class Observation:
    stamp_ns: int
    hits_m: np.ndarray
    clear_keys: np.ndarray

    def isValid(self) -> bool:
        """@brief 核对缓存内的时间、三维点列及穿越键。
        @return 缓存结构完整且时间有效时返回真。
        """
        return self.stamp_ns > 0 and self.hits_m.shape[1:] == (XYZ,) and self.clear_keys.ndim == 1


class Associator:
    def __init__(self, config: Tracking):
        """@brief 创建单写者候选关联器，所有输入必须处于相同世界系。
        @param config 已通过合法性校验的配置。
        """
        self.config = config
        self.background = deque(maxlen=config.free_frames)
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
        while self.background and (stamp_ns - self.background[0].stamp_ns) / NS_PER_S > maximum_s:
            self.background.popleft()
        for prior in self.background:
            votes += np.isin(hit_keys, prior.clear_keys, assume_unique=True)

        # 留出时间间隔，防止紧邻的旧位置导致整簇运动目标被抑制。
        surfaces = [prior.hits_m for prior in self.background
                    if (stamp_ns - prior.stamp_ns) / NS_PER_S >= self.config.background_lag_s
                    and len(prior.hits_m)]

        self.previous = {key: track for key, track in self.previous.items()
                         if (stamp_ns - track.last().stamp_ns) / NS_PER_S <= self.config.max_gap_s}
        current = self.detect(stamp_ns, hits_m, votes, surfaces)

        # 所有回波都要进入背景，防止误检反复抹除静态表面、长期自我续跟。
        frame = Observation(stamp_ns, hits_m.copy(), keys(clear_m, self.config.resolution_m))
        if not frame.isValid():
            raise ValueError("Invalid observation")
        self.background.append(frame)
        return current

    def detect(self, stamp_ns: int, hits_m: np.ndarray, votes: np.ndarray, surfaces: list) -> Positions:
        """@brief 先从穿越证据建立强候选，再允许弱簇续接已有轨迹。
        @param stamp_ns 采样时刻（纳秒）。
        @param hits_m 当前世界格心（米）。
        @param votes 此前有效穿越帧数。
        @param surfaces 已达到时间间隔的背景表面。
        @return 当前真实命中的关联结果，绝不把纯外推反馈给检测。
        """
        # 预测位置附近即使自由票已过期，也允许真实回波参与续跟。起跟仍单独检查票数。
        cfg = self.config
        candidate = votes >= cfg.minimum_clear
        if self.previous and len(hits_m):
            estimates = [track.project(stamp_ns, cfg.association_speed_m_s) for track in self.previous.values()]
            distances, _ = cKDTree(estimates).query(hits_m)
            candidate |= distances <= np.sqrt(XYZ) * cfg.resolution_m
        points = hits_m[candidate]
        if not len(points):
            return {}

        # 旧表面的同格回波禁止用于恢复，邻近格可以支持新表面，但不能单独发起轨迹。
        radius = cfg.background_radius_cells * cfg.resolution_m
        new_surface = votes[candidate] >= cfg.minimum_clear
        if surfaces:
            distance, _ = cKDTree(np.concatenate(surfaces)).query(points, distance_upper_bound=radius)
            distinct = distance > 0
            points = points[distinct]
            new_surface = new_surface[distinct] & (distance[distinct] > radius)
        if not len(points):
            return {}

        # 只有强种子计入起跟门限，弱支持仅改善中心或续接。
        labels = components(points, cfg.resolution_m)
        sizes = np.bincount(labels)
        seeds = np.bincount(labels, weights=new_surface)
        sums = np.zeros((len(sizes), XYZ))
        np.add.at(sums, labels, points)
        centers = sums / sizes[:, None]
        strong = seeds >= cfg.minimum_cells
        weak = (~strong) & (sizes >= cfg.recovery_cells)
        return self.assign(stamp_ns, centers[strong], centers[weak])

    def match(self, stamp_ns: int, centers_m: np.ndarray, ids: list) -> Dict[int, int]:
        """@brief 用预测距离做一对一分配，末次测量的最大位移仍是硬门限。
        @param stamp_ns 当前时刻（纳秒）。
        @param centers_m 当前候选中心（米）。
        @param ids 本轮可用的轨迹 ID。
        @return 候选序号到历史 ID 的部分映射。
        """
        if not ids or not len(centers_m):
            return {}
        tracks = [self.previous[key] for key in ids]
        speed = self.config.association_speed_m_s
        elapsed_s = np.array([(stamp_ns - track.last().stamp_ns) / NS_PER_S for track in tracks])
        old = np.stack([track.last().center_m for track in tracks])
        projected = np.stack([track.project(stamp_ns, speed) for track in tracks])

        # 量化不确定度按格对角线估计。惩罚值超过任意可行匹配总和。
        delta = np.linalg.norm(old[:, None, :] - centers_m[None, :, :], axis=-1)
        limits = np.sqrt(XYZ) * self.config.resolution_m + speed * elapsed_s
        allowed = delta <= limits[:, None]
        costs = np.linalg.norm(projected[:, None, :] - centers_m[None, :, :], axis=-1)
        penalty = (min(costs.shape) + 1) * (costs.max() + self.config.resolution_m)
        rows, columns = linear_sum_assignment(np.where(allowed, costs, penalty))
        return {col: ids[row] for row, col in zip(rows, columns) if allowed[row, col]}

    def assign(self, stamp_ns: int, centers_m: np.ndarray, weak_m: Optional[np.ndarray] = None) -> Positions:
        """@brief 单写者按高支持优先关联，弱候选禁止新建编号。
        @param stamp_ns 严格递增的采样时刻（纳秒）。
        @param centers_m 高支持候选中心（米）。
        @param weak_m 可选弱候选中心（米）。
        @return 每个编号至多一条观测，不含失联轨迹。
        """
        matched = self.match(stamp_ns, centers_m, list(self.previous))
        remaining = sorted(set(self.previous) - set(matched.values()))
        current = {}
        if weak_m is not None:
            recovered = self.match(stamp_ns, weak_m, remaining)
            current = {key: weak_m[index] for index, key in recovered.items()}

        # 两阶段均完成后再写入，避免同一帧重复分配或重复计数。
        for index, center in enumerate(centers_m):
            if index not in matched:
                matched[index] = self.next_id
                self.next_id += 1
            current[matched[index]] = center
        for key, center in current.items():
            if key not in self.previous:
                self.previous[key] = Track(self.config.velocity_frames)
            self.previous[key].points.append(ObservationPoint(stamp_ns, center.copy()))
        return current
