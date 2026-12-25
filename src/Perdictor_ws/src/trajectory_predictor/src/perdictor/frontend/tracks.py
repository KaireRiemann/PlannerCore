"""有限时域的点簇对齐、位置速度滤波与强弱两阶段关联。"""
from collections import deque
from typing import Dict, List

import numpy as np
from scipy.optimize import linear_sum_assignment

from perdictor.core.tracking import NS_PER_S, Positions
from perdictor.frontend.types import Detection, PLANAR, POSITION, STATE_SIZE, Settings, VELOCITY, XYZ, Z

WEAK_BLEND = .65
STRONG_BLEND = .25
INITIAL_VELOCITY_STD_M_S = 2.


class Filter:
    def __init__(self, item: Detection, stamp_ns: int, cfg: Settings):
        """@brief 仅用强回波初始化世界系中心和未知速度，独立保留最近点簇。
        @param item 当前检测，中心单位米。
        @param stamp_ns 首次观测时刻（纳秒）。
        @param cfg 滤波与点云历史配置。
        """
        self.cfg = cfg
        self.support = len(item.points_m)
        self.coherent = False
        self.state = np.concatenate([item.center_m, np.zeros(XYZ)])
        self.cov = np.eye(STATE_SIZE)
        self.cov[POSITION, POSITION] *= (cfg.center_std_m * item.noise_scale) ** 2
        self.cov[VELOCITY, VELOCITY] *= INITIAL_VELOCITY_STD_M_S ** 2
        self.stamp_ns = stamp_ns
        self.history = deque(maxlen=cfg.history_frames - 1)
        self.remember(item, stamp_ns)

    def remember(self, item: Detection, stamp_ns: int):
        """@brief 缓存水平去平移的原始簇，短窗内保留绝对高度以补齐顶底面。
        @param item 当前检测（世界系米），内部复制。
        @param stamp_ns 实测采样时间（纳秒）。
        """
        if not self.cfg.use_fusion:
            return
        local = item.points_m.copy()
        local[:, PLANAR] -= self.state[PLANAR]
        self.history.append((stamp_ns, local))

    def project(self, stamp_ns: int) -> np.ndarray:
        """@brief 由末次实测时刻直接传播，未匹配帧不刷新状态。
        @param stamp_ns 当前采样时刻（纳秒）。
        @return 世界系先验位置（米）。
        """
        dt_s = (stamp_ns - self.stamp_ns) / NS_PER_S
        return self.state[POSITION] + self.state[VELOCITY] * dt_s

    def align(self, item: Detection, stamp_ns: int) -> np.ndarray:
        """@brief 用预测位移对齐近期表面，在回波稀疏时补足被遮挡的边界。
        @param item 本帧真实测量，绝不接受纯外推。
        @param stamp_ns 当前帧采样时间（纳秒）。
        @return 供滤波更新的三维测量（米），强曲面拟合保留水平中心。
        """
        cfg = self.cfg
        if not cfg.use_fusion or item.sphere:
            return item.center_m
        prior = self.project(stamp_ns)
        prior[Z] = 0.
        recent = [points + prior for stamp, points in self.history
                  if (stamp_ns - stamp) / NS_PER_S <= cfg.max_gap_s]
        if not recent:
            return item.center_m

        # 历史点已减去相应的水平中心，短窗高度近似不变，禁止无命中时输出。
        merged = np.vstack([item.points_m, *recent])
        midpoint = (merged.max(axis=0) + merged.min(axis=0)) / 2
        weak = len(item.points_m) < cfg.birth_points
        blend = WEAK_BLEND if weak else STRONG_BLEND
        center = (1 - blend) * item.center_m + blend * midpoint
        center[Z] = midpoint[Z]
        if item.fitted:
            center[PLANAR] = item.center_m[PLANAR]
        return center

    def correct(self, item: Detection, stamp_ns: int):
        """@brief 按实际时间离散匀速系统，测量稀疏时降低增益。
        @param item 已关联的当前帧检测。
        @param stamp_ns 严格晚于末次更新的采样时间（纳秒）。
        """
        dt_s = (stamp_ns - self.stamp_ns) / NS_PER_S
        cfg = self.cfg
        transition = np.eye(STATE_SIZE)
        transition[POSITION, VELOCITY] = np.eye(XYZ) * dt_s
        gain_a = np.vstack([np.eye(XYZ) * dt_s ** 2 / 2, np.eye(XYZ) * dt_s])
        process = (gain_a @ gain_a.T) * cfg.acceleration_std_m_s2 ** 2
        predicted = transition @ self.cov @ transition.T + process

        # 仅位置可观测。Joseph 形式减少连续多次更新的数值不对称。
        uncertainty = max(item.noise_scale, cfg.birth_points / len(item.points_m))
        noise = np.eye(XYZ) * (uncertainty * cfg.center_std_m) ** 2
        if not item.sphere:
            noise[Z, Z] = (uncertainty * cfg.vertical_std_m) ** 2
        innovation = predicted[POSITION, POSITION] + noise
        gain = np.linalg.solve(innovation, predicted[POSITION, :]).T
        difference = self.align(item, stamp_ns) - self.project(stamp_ns)

        # 已匹配的两帧须与短期运动预测相容，单帧稀疏噪声不积累为强证据。
        if np.linalg.norm(difference) <= cfg.link_m:
            self.support += len(item.points_m)
            self.coherent = True
        elif not self.coherent:
            self.support = len(item.points_m)

        self.state = transition @ self.state + gain @ difference
        self.state[VELOCITY] /= max(1., np.linalg.norm(self.state[VELOCITY]) / cfg.speed_limit_m_s)
        residual = np.eye(STATE_SIZE)
        residual[:, POSITION] -= gain
        self.cov = residual @ predicted @ residual.T + gain @ noise @ gain.T
        self.stamp_ns = stamp_ns
        self.remember(item, stamp_ns)


class Tracks:
    def __init__(self, cfg: Settings):
        """@brief 构造单写者轨迹集合，不复用已回收的编号。
        @param cfg 已验证的时域和关联配置。
        """
        self.cfg = cfg
        self.active: Dict[int, Filter] = {}
        self.next_id = 1

    def associate(self, ids: list, items: List[Detection], stamp_ns: int) -> dict:
        """@brief 在运动预测和物理可达范围双门限内完成一对一分配。
        @param ids 该轮可用的已有目标 ID。
        @param items 该轮检测簇。
        @param stamp_ns 当前采样时间（纳秒）。
        @return 检测序号到轨迹编号的部分映射。
        """
        if not ids or not items:
            return {}
        tracks = [self.active[key] for key in ids]
        positions = np.stack([item.center_m for item in items])
        projected = np.stack([track.project(stamp_ns) for track in tracks])
        old = np.stack([track.state[POSITION] for track in tracks])
        elapsed = np.array([(stamp_ns - track.stamp_ns) / NS_PER_S for track in tracks])
        allowance = self.cfg.half_depth_m + self.cfg.speed_limit_m_s * elapsed
        costs = np.linalg.norm(projected[:, None, :] - positions[None, :, :], axis=-1)
        distance = np.linalg.norm(old[:, None, :] - positions[None, :, :], axis=-1)
        valid = (distance <= allowance[:, None]) & (costs <= allowance[:, None])
        return self.solve(ids, costs, valid)

    def solve(self, ids: list, costs: np.ndarray, valid: np.ndarray) -> dict:
        """@brief 优先最大化可行关联数，同数时最小化代价，矩阵两维须非空。
        @param ids 按行排列的已有轨迹编号。
        @param costs 行轨迹列观测，非负距离代价（米）。
        @param valid 同形可达掩码。
        @return 观测列号到轨迹 ID 的一对一映射。
        """
        penalty = (min(costs.shape) + 1) * (costs.max() + self.cfg.cell_m)
        rows, cols = linear_sum_assignment(np.where(valid, costs, penalty))
        return {col: ids[row] for row, col in zip(rows, cols) if valid[row, col]}

    def update(self, stamp_ns: int, items: List[Detection]) -> Positions:
        """@brief 先分配强回波，仅允许低支持度点簇续跟，空帧只推进过期检查。
        @param stamp_ns 本次采样时刻（纳秒），单调递增。
        @param items 当前帧非空实测簇的列表。
        @return 仅有真实输入支持的当前 ID 和估计位置（世界系米）。
        """
        self.active = {key: track for key, track in self.active.items()
                       if (stamp_ns - track.stamp_ns) / NS_PER_S <= self.cfg.max_gap_s}
        strong = [item for item in items if len(item.points_m) >= self.cfg.birth_points]
        weak = [item for item in items if len(item.points_m) < self.cfg.birth_points]
        return self.assign(stamp_ns, strong, weak)

    def create(self, item: Detection, stamp_ns: int) -> Filter:
        """@brief 由唯一归属的强检测创建当前跟踪器持有的新身份。
        @param item 世界系观测，米。
        @param stamp_ns 当前采样纳秒。
        @return 尚未接收第二次测量的独立滤波器。
        """
        return Filter(item, stamp_ns, self.cfg)

    def assign(self, stamp_ns: int, strong: List[Detection], weak: List[Detection]) -> Positions:
        """@brief 对完成生存期和证据分级的候选执行两轮互斥分配。
        @param stamp_ns 本次采样时刻（纳秒），调用方已剔除过期轨迹。
        @param strong 允许初始化新轨迹的观测。
        @param weak 仅能更新已有轨迹的观测。
        @return 同一时刻有实测支撑的轨迹中心副本，单位米。
        """
        primary = self.associate(list(self.active), strong, stamp_ns)
        remaining = sorted(set(self.active) - set(primary.values()))
        secondary = self.associate(remaining, weak, stamp_ns)

        # 两轮分配独立完成后再提交状态，防止同一观测时刻重复更新。
        current = {}
        for index, key in secondary.items():
            self.active[key].correct(weak[index], stamp_ns)
            current[key] = self.active[key].state[POSITION].copy()
        for index, item in enumerate(strong):
            if index in primary:
                key = primary[index]
                self.active[key].correct(item, stamp_ns)
            else:
                key = self.next_id
                self.next_id += 1
                self.active[key] = self.create(item, stamp_ns)
            current[key] = self.active[key].state[POSITION].copy()
        return current
