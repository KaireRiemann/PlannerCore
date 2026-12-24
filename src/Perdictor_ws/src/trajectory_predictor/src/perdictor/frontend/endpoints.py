"""有限半径、有限寿命的静态端点记忆，按光心位置滚动。"""
import math

import numpy as np
import torch

from perdictor.frontend.types import XYZ, MAX_SIDE

HALO = 1


class Endpoints:
    def __init__(self, radius_m: float, cell_m: float, device: str):
        """@brief 给当前视点半径及膨胀邻域分配无混叠循环格。
        @param radius_m 最大处理半径（米）。
        @param cell_m 端点分辨率（米）。
        @param device cpu 或 cuda，缓存归单个检测器独占。
        """
        self.cell_m = cell_m
        self.half = math.ceil(radius_m / cell_m) + HALO
        self.side = 2 * self.half + 1
        if self.side > MAX_SIDE:
            raise ValueError("Endpoint cache exceeds memory limit")
        self.stride = torch.tensor([self.side ** 2, self.side, 1], device=device)
        axis = torch.arange(-HALO, HALO + 1, device=device)
        self.neighbors = torch.cartesian_prod(axis, axis, axis)
        self.until_ns = torch.empty(self.side ** XYZ, dtype=torch.long, device=device)
        self.clear()

    def clear(self):
        """@brief 清除所有有效期，零时刻早于任何合法测量。"""
        self.lower = None
        self.until_ns.zero_()

    def move(self, sensor_m: np.ndarray):
        """@brief 只清除滚动后新进入窗口的薄片，防止环绕地址继承远处旧表面。
        @param sensor_m 同刻光心世界坐标（米），单线程。
        """
        lower = np.floor(sensor_m / self.cell_m).astype(np.int64) - self.half
        previous = self.lower
        self.lower = lower
        if previous is None:
            return
        if np.any(np.abs(previous - lower) >= self.side):
            self.until_ns.zero_()
            return

        # 正向运动时新高端与移出的低端在模地址下相同，反向同理。
        volume = self.until_ns.view(*([self.side] * XYZ))
        for axis, (old, new) in enumerate(zip(previous, lower)):
            if old == new:
                continue
            start = int(min(old, new) % self.side)
            length = int(abs(new - old))
            first = min(self.side - start, length)
            volume.narrow(axis, start, first).zero_()
            if length > first:
                volume.narrow(axis, 0, length - first).zero_()

    def indices(self, cells: torch.Tensor) -> torch.Tensor:
        """@brief 将有效窗口内的世界格坐标映射到循环存储。
        @param cells 末维为 XYZ 的整型坐标。
        @return 与前导维度相同的扁平地址。
        """
        return ((cells % self.side) * self.stride).sum(dim=-1)

    def record(self, cells: torch.Tensor, expiry_ns: int):
        """@brief 仅写当前背景端点的邻域，未命中区域不作更新。
        @param cells 世界格整数坐标，调用方已剔除前景。
        @param expiry_ns 端点有效截止时刻（含，纳秒）。
        """
        keys = self.indices(cells[:, None, :] + self.neighbors)
        self.until_ns.index_fill_(0, keys.flatten(), expiry_ns)
