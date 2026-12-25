"""点云前端的纯内存契约。"""
from dataclasses import dataclass, fields

import numpy as np

from perdictor.core.model import XYZ

X, Y, Z = range(XYZ)
PLANAR = slice(X, Z)
STATE_SIZE = 2 * XYZ
POSITION = slice(0, XYZ)
VELOCITY = slice(XYZ, STATE_SIZE)


@dataclass(frozen=True)
class Settings:
    background_frames: int = 10
    cell_m: float = .075
    extent_m: float = 10.
    reset_gap_s: float = 1.
    max_origin_shift_m: float = .05
    link_m: float = .65
    height_scale: float = .25
    birth_points: int = 4
    max_width_m: float = 1.6
    max_height_m: float = 2.5
    half_depth_m: float = .35
    fit_tolerance_m: float = .012
    history_frames: int = 4
    max_gap_s: float = .8
    speed_limit_m_s: float = 4.
    acceleration_std_m_s2: float = 5.
    center_std_m: float = .06
    vertical_std_m: float = .14
    use_geometry: bool = True
    use_fusion: bool = True

    def isValid(self) -> bool:
        """@brief 约束物理量及常驻显存规模，强制布尔开关和帧数为正确类型。
        @return 非有限值、错误类型、无效时域或超大参考栅格返回假。
        """
        for field in fields(self):
            value = getattr(self, field.name)
            if field.type is bool:
                if type(value) is not bool:
                    return False
                continue
            if field.type is int and type(value) is not int:
                return False
            if type(value) not in (int, float) or not np.isfinite(value) or value <= 0:
                return False
        return (self.max_gap_s < self.reset_gap_s and self.cell_m < self.link_m
                and 2 * self.extent_m / self.cell_m <= MAX_SIDE
                and self.history_frames >= 2 and self.birth_points >= 2
                and self.fit_tolerance_m < self.half_depth_m < self.max_width_m / 2)


MAX_SIDE = 512


@dataclass(frozen=True)
class Detection:
    points_m: np.ndarray
    center_m: np.ndarray
    fitted: bool
    sphere: bool = False
    noise_scale: float = 1.
    strong: int = 0
    patch_score: float = 0.
    sparse_score: float = 0.

    def isValid(self) -> bool:
        """@brief 验证点簇与几何估计，供单帧算法边界检查。
        @return 真实点集非空且三维中心有限时返回真。
        """
        return (len(self.points_m) > 0 and self.points_m.shape[1:] == (XYZ,)
                and self.center_m.shape == (XYZ,) and bool(np.isfinite(self.center_m).all())
                and 0 <= self.strong <= len(self.points_m) and 0 <= self.patch_score <= 1 and 0 <= self.sparse_score <= 1
                and np.isfinite(self.noise_scale) and self.noise_scale >= 1.)
