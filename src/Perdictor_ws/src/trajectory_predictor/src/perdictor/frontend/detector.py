"""独立于地图的世界系动态点云前端。"""
from typing import Optional

import numpy as np

from perdictor.core.tracking import NS_PER_S, Positions
from perdictor.frontend.geometry import estimate
from perdictor.frontend.surface import Surface, clusters
from perdictor.frontend.tracks import Tracks
from perdictor.frontend.types import Settings, XYZ, Detection
from perdictor.frontend.visibility import DepthHistory, Visibility


DENSE_FACTOR = 2


class ViewChanged(ValueError):
    """雷达已离开静态参考视点，调用方不得将异常转为空闲帧。"""


class Detector:
    def __init__(self, cfg: Settings, device: str, visibility: Optional[Visibility] = None):
        """@brief 建立独立检测状态，配置无效或设备不可用时拒绝启动。
        @param cfg 世界系尺度和时域参数。
        @param device cpu 或 cuda。
        @param visibility 移动视点参数，为空时沿用固定视点校准。
        """
        if not cfg.isValid() or device not in ("cpu", "cuda"):
            raise ValueError("Invalid cloud detector configuration")
        self.cfg = cfg
        self.device = device
        self.visibility = visibility
        self.surface = DepthHistory(visibility, device, cfg.extent_m) if visibility else Surface(cfg, device)
        self.tracks = Tracks(cfg)
        self.last_ns = None
        self.reference_sensor_m = None

    def confirmed(self, key: int) -> bool:
        """@brief 稠密观测直接确认，稀疏观测须跨帧满足位置创新约束。
        @param key 当前移动前端的有效轨迹编号。
        @return 可向预测器发布并允许下帧补点时为真。
        """
        track = self.tracks.active[key]
        if track.support < self.visibility.support:
            return False
        return track.coherent or track.support >= DENSE_FACTOR * self.visibility.support

    def supported(self, item: Detection, points_m: np.ndarray, priors_m: np.ndarray) -> bool:
        """@brief 预测附近保留弱观测，其余候选需在局部回波中占据足够比例。
        @param item 本帧几何拟合。
        @param points_m 完整世界系点集（米）。
        @param priors_m 有效轨迹的预测中心（米），可为空。
        @return 有足够实测支持时为真，拒绝静态轮廓边缘的孤立变化。
        """
        if len(item.points_m) < self.visibility.min_returns:
            return False
        if any(np.linalg.norm(item.center_m - prior) <= self.cfg.link_m for prior in priors_m):
            return True

        distances = np.linalg.norm(points_m - item.center_m, axis=1)
        nearby = np.count_nonzero(distances < self.cfg.link_m)
        return len(item.points_m) >= self.visibility.min_share * nearby

    def measurements(self, stamp_ns: int, points_m: np.ndarray, sensor_m: np.ndarray) -> list:
        """@brief 选择参考模型并估计同一时刻的几何中心。
        @param stamp_ns 当前单调采样时刻（纳秒）。
        @param points_m 世界系当前回波（米）。
        @param sensor_m 世界系当前雷达位置（米）。
        @return 含真实点支撑的观测列表，几何异常抛错。
        """
        if self.visibility:
            priors = np.array([track.project(stamp_ns) for key, track in self.tracks.active.items()
                               if self.confirmed(key) and (stamp_ns - track.stamp_ns) / NS_PER_S <= self.cfg.max_gap_s])
            foreground = self.surface.foreground(stamp_ns, points_m, sensor_m, priors)
        else:
            foreground = self.surface.foreground(points_m)
            if self.reference_sensor_m is None and self.surface.count:
                self.reference_sensor_m = sensor_m.copy()

        items = estimate(clusters(foreground, self.cfg), sensor_m, self.cfg, self.device)
        if not all(item.isValid() for item in items):
            raise ValueError("Invalid geometry")
        if self.visibility and self.visibility.use_consistency:
            return [item for item in items if self.supported(item, points_m, priors)]
        return items

    def update(self, stamp_ns: int, points_m: np.ndarray, sensor_m: np.ndarray) -> Positions:
        """@brief 串行消费已配准点云，长间隔后重新采集静态表面。
        @param stamp_ns 严格递增的正采样时刻（纳秒）。
        @param points_m 世界系浮点 XYZ 数组（米），无回波时形状为 0×3。
        @param sensor_m 同帧雷达光心的世界坐标（米）。
        @return ID 到当前测量中心的映射，空帧不外推。时间或坐标错误时拒绝处理。固定模式离开校准视点抛 ViewChanged。
        """
        if stamp_ns <= 0 or (self.last_ns is not None and stamp_ns <= self.last_ns):
            raise ValueError("Non-increasing scan stamp")
        if points_m.ndim != 2 or points_m.shape[1] != XYZ or sensor_m.shape != (XYZ,):
            raise ValueError("Expected world XYZ")
        if not np.isfinite(points_m).all() or not np.isfinite(sensor_m).all():
            raise ValueError("Nonfinite cloud or origin")

        # 已配准不代表可见表面相同。超出标定视点的世界坐标不能解释为动态前景。
        if self.reference_sensor_m is not None:
            shift_m = np.linalg.norm(sensor_m - self.reference_sensor_m)
            if shift_m > self.cfg.max_origin_shift_m:
                raise ViewChanged("Outside fixed LiDAR reference. No targets published.")
        if self.last_ns is not None and (stamp_ns - self.last_ns) / NS_PER_S > self.cfg.reset_gap_s:
            self.surface.clear()
            self.tracks.active.clear()

        # 未确认轨迹仍可积累下一帧的实测证据，不向预测器回填历史。
        items = self.measurements(stamp_ns, points_m, sensor_m)
        self.last_ns = stamp_ns
        current = self.tracks.update(stamp_ns, items)
        if self.visibility and self.visibility.use_consistency:
            return {key: value for key, value in current.items() if self.confirmed(key)}
        return current
