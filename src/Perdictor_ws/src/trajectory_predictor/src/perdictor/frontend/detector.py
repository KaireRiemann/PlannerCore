"""独立于地图的世界系动态点云前端。"""
import numpy as np

from perdictor.core.tracking import NS_PER_S, Positions
from perdictor.frontend.geometry import estimate
from perdictor.frontend.surface import Surface, clusters
from perdictor.frontend.tracks import Tracks
from perdictor.frontend.types import Settings, XYZ


class ViewChanged(ValueError):
    """雷达已离开静态参考视点，调用方不得将异常转为空闲帧。"""


class Detector:
    def __init__(self, cfg: Settings, device: str):
        """@brief 建立独立检测状态，配置无效或设备不可用时拒绝启动。
        @param cfg 世界系尺度和时域参数。
        @param device cpu 或 cuda。
        """
        if not cfg.isValid() or device not in ("cpu", "cuda"):
            raise ValueError("Invalid cloud detector configuration")
        self.cfg = cfg
        self.device = device
        self.surface = Surface(cfg, device)
        self.tracks = Tracks(cfg)
        self.last_ns = None
        self.reference_sensor_m = None

    def update(self, stamp_ns: int, points_m: np.ndarray, sensor_m: np.ndarray) -> Positions:
        """@brief 串行消费已配准点云，长间隔后重新采集静态表面。
        @param stamp_ns 严格递增的正采样时刻（纳秒）。
        @param points_m 世界系浮点 XYZ 数组（米），无回波时形状为 0×3。
        @param sensor_m 同帧雷达光心的世界坐标（米）。
        @return ID 到当前测量中心的映射，空帧不外推。时间或坐标错误时拒绝处理。离开校准视点抛 ViewChanged。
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

        # 当前帧的真实回波是唯一检测来源，历史仅用于对齐和滤波。
        foreground = self.surface.foreground(points_m)
        if self.reference_sensor_m is None and self.surface.count:
            self.reference_sensor_m = sensor_m.copy()
        items = estimate(clusters(foreground, self.cfg), sensor_m, self.cfg, self.device)
        if not all(item.isValid() for item in items):
            raise ValueError("Invalid geometry")
        self.last_ns = stamp_ns
        return self.tracks.update(stamp_ns, items)
