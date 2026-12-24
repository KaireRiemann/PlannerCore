"""距离自适应起跟、遮挡保号和真实回波支持的局部重捕获。"""
from dataclasses import dataclass, fields, replace
import math

import numpy as np
import torch
from torch import Tensor

from perdictor.core.tracking import NS_PER_S, Positions
from perdictor.frontend.geometry import estimate
from perdictor.frontend.surface import cluster_indices
from perdictor.frontend.temporal import PatchNet, encode_patch
from perdictor.frontend.tracks import Filter, Tracks
from perdictor.frontend.types import Settings, POSITION, VELOCITY, XYZ
from perdictor.frontend.visibility import DepthRing, Visibility


@dataclass(frozen=True)
class Recovery:
    adaptive: bool = True
    search: bool = True
    occlusion: bool = True
    warmup_frames: int = 10
    sparse_noise_scale: float = 3.
    dense_points: int = 60
    foreground_score: float = .65
    far_score: float = .55
    local_score: float = .3
    reference_m: float = 3.
    min_birth: int = 3
    occluded_s: float = 3.
    blocked_share: float = .5
    velocity_decay_s: float = .55
    growth_m_s: float = .45
    drift_m_s: float = 2.
    age_penalty_m_s: float = .45
    travel_weight: float = .3
    sparse_limit_m: float = .6
    max_weak_s: float = .4
    max_search_m: float = .95

    def isValid(self) -> bool:
        """@brief 检查显式开关、分类门限及空间时间量。
        @return 所有值可用且弱证据门限低于起跟门限时返回真。
        """
        for field in fields(self):
            value = getattr(self, field.name)
            if field.type is bool:
                if type(value) is not bool:
                    return False
                continue
            if type(value) not in (float, int) or not np.isfinite(value) or value <= 0:
                return False
        if type(self.dense_points) is not int or type(self.warmup_frames) is not int:
            return False
        return (type(self.min_birth) is int and self.min_birth >= 2 and self.blocked_share <= 1
                and self.sparse_noise_scale >= 1 and self.min_birth <= self.dense_points
                and self.local_score < self.far_score <= self.foreground_score <= 1)


class RecoveryTracks(Tracks):
    def __init__(self, cfg: Settings, policy: Recovery):
        """@brief 保存仅在当前遮挡期间有效的身份集合。
        @param cfg 已验证的运动和几何参数。
        @param policy 遮挡与重捕获策略，单写者独占。
        """
        super().__init__(cfg)
        self.policy = policy
        self.blocked = set()

    def prior(self, track: Filter, stamp_ns: int) -> np.ndarray:
        """@brief 长缺测时衰减匀速位移，避免噪声速度使搜索中心发散。
        @param track 上次真实更新的滤波器。
        @param stamp_ns 当前采样时刻（纳秒）。
        @return 用于关联和局部搜索的世界系位置（米），不修改滤波器。
        """
        elapsed_s = (stamp_ns - track.stamp_ns) / NS_PER_S
        if not self.policy.occlusion or elapsed_s <= self.policy.velocity_decay_s:
            return track.project(stamp_ns)
        decay_s = self.policy.velocity_decay_s
        effective_s = decay_s * (2 - math.exp(1 - elapsed_s / decay_s))
        return track.state[POSITION] + track.state[VELOCITY] * effective_s

    def prepare(self, stamp_ns: int, points: Tensor, origin: Tensor) -> dict:
        """@brief 在预测中心对应的角锥内检查前置遮挡，仅保留证据支持的休眠 ID。
        @param stamp_ns 采样时刻（纳秒），单调递增。
        @param points 当前世界系点云（米）。
        @param origin 当前世界系雷达光心（米）。
        @return 未过期 ID 到世界系搜索中心（米）的映射。
        """
        policy = self.policy
        elapsed = {key: (stamp_ns - track.stamp_ns) / NS_PER_S for key, track in self.active.items()}
        centers = {key: self.prior(track, stamp_ns) for key, track in self.active.items()
                   if elapsed[key] <= policy.occluded_s}

        # 只有常规关联期限内确认的遮挡可以延长寿命，已过期目标不能被新遮挡复活。
        eligible = {key: point for key, point in centers.items()
                    if elapsed[key] <= self.cfg.max_gap_s and self.active[key].coherent}
        if policy.occlusion and eligible and len(points):
            self.blocked.update(self.occluded(eligible, points, origin))

        keep = {key for key in centers if elapsed[key] <= self.cfg.max_gap_s or key in self.blocked}
        self.blocked.intersection_update(keep)
        self.active = {key: value for key, value in self.active.items() if key in keep}
        return {key: centers[key] for key in self.active}

    def occluded(self, centers: dict, points: Tensor, origin: Tensor) -> set:
        """@brief 在批量目标视锥统计早于目标前表面的回波比例，无覆盖不判遮挡。
        @param centers 预测中心字典，世界系米。
        @param points 同帧世界系真实回波（米）。
        @param origin 雷达光心（米）。
        @return 被更近实体遮挡的轨迹编号集合。
        """
        offsets = points - origin
        vectors = origin.new_tensor(np.stack(list(centers.values()))) - origin
        distance = vectors.norm(dim=1)
        rays = torch.nn.functional.normalize(offsets, dim=1)
        axial = rays @ vectors.T
        lateral_sq = distance.square() - axial.square()
        cone = (axial > 0) & (lateral_sq <= self.cfg.half_depth_m ** 2)
        closer = offsets.norm(dim=1, keepdim=True) < distance - self.cfg.half_depth_m
        count = cone.sum(0)
        covered = (cone & closer).sum(0) >= count * self.policy.blocked_share
        mask = covered & (count >= self.cfg.birth_points)
        return {key for key, blocked in zip(centers, mask.tolist()) if blocked}

    def local(self, stamp_ns: int, points: Tensor, centers: dict) -> Tensor:
        """@brief 对当前弱候选批量计算按缺测时长扩张的预测邻域。
        @param stamp_ns 当前采样时刻（纳秒）。
        @param points 世界系弱证据点（米）。
        @param centers 当前存活目标预测位置（米）。
        @return 进入至少一个搜索邻域的点掩码，无先验或未启用时全假。
        """
        if not self.policy.search or not centers or not len(points):
            return torch.zeros(len(points), device=points.device, dtype=torch.bool)
        elapsed_s = points.new_tensor([(stamp_ns - self.active[key].stamp_ns) / NS_PER_S for key in centers])
        radius = self.cfg.half_depth_m + self.cfg.cell_m + elapsed_s * self.policy.growth_m_s
        distances = torch.cdist(points, points.new_tensor(np.stack(list(centers.values()))))
        return (distances <= radius.clamp_max(self.policy.max_search_m)).any(1)

    def associate(self, ids: list, items: list, stamp_ns: int) -> dict:
        """@brief 长缺测时依靠衰减运动预测与末次位置联合约束，限制旧 ID 抢占。
        @param ids 未分配轨迹编号。
        @param items 剩余观测，世界系米。
        @param stamp_ns 当前扫描采样纳秒。
        @return 通过可达性约束的观测索引到 ID 映射。
        """
        if not self.policy.occlusion:
            return super().associate(ids, items, stamp_ns)
        if not ids or not items:
            return {}
        tracks = [self.active[key] for key in ids]
        elapsed = np.array([(stamp_ns - track.stamp_ns) / NS_PER_S for track in tracks])
        predicted = np.stack([self.prior(track, stamp_ns) for track in tracks])
        previous = np.stack([track.state[POSITION] for track in tracks])
        current = np.stack([item.center_m for item in items])
        innovation = np.linalg.norm(predicted[:, None, :] - current, axis=-1)
        travel = np.linalg.norm(previous[:, None, :] - current, axis=-1)

        # 用上次位置抑制短期速度噪声，并给久未更新的候选加上时间代价。
        allowance = self.cfg.half_depth_m + elapsed * self.cfg.speed_limit_m_s
        gate = np.minimum(allowance, self.cfg.link_m + elapsed * self.policy.drift_m_s)
        valid = (travel <= allowance[:, None]) & (innovation <= gate[:, None])
        sparse = np.array([len(item.points_m) < self.policy.min_birth for item in items])

        # 短暂稀疏回波只续近期轨迹，长时遮挡后必须有足够实测点。
        close = (elapsed[:, None] <= self.policy.max_weak_s) & (innovation <= self.policy.sparse_limit_m)
        valid &= ~sparse[None, :] | close
        costs = innovation + self.policy.age_penalty_m_s * elapsed[:, None] + self.policy.travel_weight * travel
        return self.solve(ids, costs, valid)

    def threshold(self, distance_m: float) -> int:
        """@brief 根据固定角采样下投影面积的距离平方衰减降低起跟点数。
        @param distance_m 雷达到簇中心距离（米），非负。
        @return 起跟所需的高分点数，近处保留原阈值。
        """
        if not self.policy.adaptive:
            return self.cfg.birth_points
        ratio = self.policy.reference_m / max(self.policy.reference_m, distance_m)
        return max(self.policy.min_birth, math.ceil(self.cfg.birth_points * ratio ** 2))

    def classify(self, points: Tensor, origin: Tensor, selected: Tensor, high: Tensor):
        """@brief 由点级局部分类恢复强弱检测，未通过独立起跟门限的簇仅可续跟。
        @param points 当前扫描世界系端点（米）。
        @param origin 世界系雷达光心（米）。
        @param selected 参与聚类的回波掩码。
        @param high 可独立支持起跟的强证据掩码。
        @return 强簇和弱簇两组检测，各自带真实回波和测量噪声倍率。
        """
        # 保存逐点证据标志，防止仅依靠补点建立新 ID。
        cloud = points[selected].cpu().numpy().astype(np.float64)
        flags = high[selected].cpu().numpy()
        indices = cluster_indices(cloud, self.cfg)
        groups = [cloud[group] for group in indices]
        sensor_m = origin.cpu().numpy().astype(np.float64)
        items = estimate(groups, sensor_m, self.cfg, points.device.type)

        # 非曲面部分观测的中心更不稳定，按高分点数降低滤波增益。
        strong = []
        secondary = []
        for group, item in zip(indices, items):
            if not item.isValid():
                raise ValueError("Invalid recovery geometry")
            count = np.count_nonzero(flags[group])
            if self.policy.adaptive and not item.fitted:
                fraction = min(1., count / self.policy.dense_points)
                scale = 1 + (1 - fraction) * (self.policy.sparse_noise_scale - 1)
                item = replace(item, noise_scale=scale)
            distance_m = np.linalg.norm(item.center_m - sensor_m)
            if count >= self.threshold(distance_m):
                strong.append(item)
            elif count or self.policy.search:
                secondary.append(item)
        return strong, secondary

    def recover(self, stamp_ns: int, points: Tensor, origin: Tensor, scores: Tensor) -> Positions:
        """@brief 合并局部弱回波和强候选，按远近分级并执行一对一关联。
        @param stamp_ns 单调递增采样纳秒。
        @param points 世界系端点（米），与分数逐行对应。
        @param origin 同帧世界系光心（米）。
        @param scores 局部点簇模型的前景分数。
        @return 只返回由真实回波更新的世界系 ID 和位置。
        """
        centers = self.prepare(stamp_ns, points, origin)
        ranges = (points - origin).norm(dim=1)
        valid = ranges <= self.cfg.extent_m
        cutoff = self.policy.foreground_score
        if self.policy.adaptive:
            # 从参考距离到两倍参考距离连续降低分数门限，远场保留下界。
            fraction = (ranges / self.policy.reference_m - 1).clamp(0., 1.)
            cutoff = cutoff - fraction * (cutoff - self.policy.far_score)
        high = valid & (scores >= cutoff)
        weak = valid & ~high & (scores >= self.policy.local_score)
        selected = high.clone()
        selected[weak] = self.local(stamp_ns, points[weak], centers)

        strong, secondary = self.classify(points, origin, selected, high)
        measured = self.assign(stamp_ns, strong, secondary)
        self.blocked.difference_update(measured)
        return measured


class RecoveryDetector:
    def __init__(self, cfg: Settings, visibility: Visibility, policy: Recovery, model: PatchNet, device: str):
        """@brief 绑定独立的时序点簇模型和遮挡跟踪状态。
        @param cfg 几何和运动参数。
        @param visibility 深度环配置。
        @param policy 自适应检测和重捕获开关。
        @param model 已验证权重的分类器，独占部署。
        @param device cpu 或 cuda。
        """
        if not cfg.isValid() or not policy.isValid() or policy.occluded_s < cfg.max_gap_s:
            raise ValueError("Invalid recovery policy")
        if policy.min_birth > cfg.birth_points or policy.warmup_frames > visibility.frames:
            raise ValueError("Incompatible recovery thresholds")
        self.cfg = cfg
        self.model = model.to(device).eval()
        self.ring = DepthRing(visibility, device)
        self.tracks = RecoveryTracks(cfg, policy)
        self.last_ns = None
        self.warmup_frames = policy.warmup_frames

    @torch.inference_mode()
    def update(self, stamp_ns: int, points_m: np.ndarray, sensor_m: np.ndarray) -> Positions:
        """@brief 串行处理世界系扫描，超时清理历史，空扫描只推进生命周期。
        @param stamp_ns 严格递增的正采样时间（纳秒）。
        @param points_m 世界系米制三维回波，调用期间只读。
        @param sensor_m 同刻世界系光心（米）。
        @return 当前实测位置，非法时间、布局或非有限值抛异常。
        """
        if stamp_ns <= 0 or (self.last_ns is not None and stamp_ns <= self.last_ns):
            raise ValueError("Non-increasing stamp")
        if points_m.ndim != 2 or points_m.shape[1] != XYZ or sensor_m.shape != (XYZ,):
            raise ValueError("Expected XYZ")
        if not np.isfinite(points_m).all() or not np.isfinite(sensor_m).all():
            raise ValueError("Invalid scan")
        if self.last_ns is not None and (stamp_ns - self.last_ns) / NS_PER_S > self.cfg.reset_gap_s:
            self.ring.clear()
            self.tracks.active.clear()
            self.tracks.blocked.clear()

        # 预热不足时暂不发布前景，仍写入历史深度。
        valid = points_m[np.any(points_m != sensor_m, axis=1)]
        points = self.ring.depth.new_tensor(valid)
        scores = points.new_zeros(len(valid))
        if len(points):
            ready = self.ring.count >= self.warmup_frames
            features = encode_patch(self.ring, stamp_ns, valid, sensor_m)
            if ready:
                scores = self.model(features).sigmoid()
        self.last_ns = stamp_ns
        return self.tracks.recover(stamp_ns, points, points.new_tensor(sensor_m), scores)
