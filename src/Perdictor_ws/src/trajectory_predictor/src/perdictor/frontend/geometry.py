"""局部坐标下的批量曲面拟合和可见表面补偿。"""
from typing import List, Tuple

import numpy as np
import torch
from torch import Tensor

from perdictor.frontend.types import Detection, PLANAR, Settings, XYZ

# 超定方程至少留出两条检验约束，拒绝仅由最少点确定的偶然球面。
MIN_FIT = XYZ + 3
RIDGE = 1e-8
MIN_FACE_SHARE = .16
MAX_BATCH = 64


def radial(offset: Tensor, valid: Tensor, cfg: Settings) -> Tuple[np.ndarray, np.ndarray]:
    """@brief 解去均值后的圆或球方程，按点到曲面的均方根距离复核。
    @param offset 各簇相对质心的二维或三维位移（米），无效槽为零。
    @param valid 有效点掩码，最后一维为一。
    @param cfg 拟合容差和尺寸范围。
    @return 批量相对圆心（米）和对应的布尔有效性掩码，退化时标志为假。
    """
    dimension = offset.size(-1)
    transposed = offset.transpose(1, 2)
    squared = offset.square().sum(dim=-1, keepdim=True)
    gram = transposed @ offset
    identity = torch.eye(dimension, device=offset.device, dtype=offset.dtype)
    regularized = gram + RIDGE * identity
    solution, info = torch.linalg.solve_ex(regularized, (transposed @ squared) / 2)
    center = solution.transpose(1, 2)

    # 将不稳定的平面拟合、过小曲率和不合物理尺度的外推拒绝在曲面分支外。
    distances = (offset - center).norm(dim=-1, keepdim=True)
    count = valid.sum(dim=1)
    radius = (distances * valid).sum(dim=1) / count
    error = ((distances - radius[:, None, :]).square() * valid).sum(dim=1) / count
    scale = gram.diagonal(dim1=1, dim2=2).sum(1) / dimension
    conditioned = torch.linalg.det(regularized) > (RIDGE ** .5) * scale ** dimension
    usable = (count >= MIN_FIT) & (error <= cfg.fit_tolerance_m ** 2)
    usable &= (radius >= cfg.cell_m) & (radius <= cfg.max_width_m / 2)
    usable &= ((info == 0) & conditioned)[:, None]
    return center.squeeze(1).cpu().numpy(), usable.squeeze(1).cpu().numpy()


def box_center(points_m: np.ndarray, sensor_m: np.ndarray, cfg: Settings) -> np.ndarray:
    """@brief 对单侧可见面补足不可观测厚度，其余轴取极值中点。
    @param points_m 当前世界系簇原始点（米）。
    @param sensor_m 本帧世界系雷达中心（米）。
    @param cfg 包含通用半厚度先验。
    @return 独立三维中心（米），不使用目标类别、尺寸或未来信息。
    """
    low = points_m.min(axis=0)
    high = points_m.max(axis=0)
    center = (low + high) / 2
    direction = np.sign(center[PLANAR] - sensor_m[PLANAR])
    near = np.where(direction > 0, low[PLANAR], high[PLANAR])
    near_share = (np.abs(points_m[:, PLANAR] - near) < cfg.fit_tolerance_m).mean(axis=0)
    spans = (high - low)[PLANAR]
    # 极少量回波无法区分两个面的方向，仅沿视线做保守的半厚度折中。
    if len(points_m) < MIN_FIT or max(spans) < cfg.cell_m:
        line = center[PLANAR] - sensor_m[PLANAR]
        norm = max(np.linalg.norm(line), cfg.cell_m)
        center[PLANAR] += line / norm * cfg.half_depth_m / 2
        return center

    # 只有平面可见时不能从单帧反推厚度，完整侧面时保留实际宽度。
    compensate = (near_share >= MIN_FACE_SHARE) & (spans < cfg.half_depth_m)
    center[PLANAR] = np.where(compensate, near + direction * cfg.half_depth_m, center[PLANAR])
    return center


def fit_batch(groups: list, device: str) -> Tensor:
    """@brief 将不等长簇打包，保留足够数值精度以处理小弧段。
    @param groups 非空点簇列表（世界系米）。
    @param device 执行批量计算的设备。
    @return 补齐后的设备张量，每点末列为有效位。
    """
    padded = np.zeros((len(groups), max(map(len, groups)), XYZ + 1))
    for index, group in enumerate(groups):
        padded[index, :len(group), :XYZ] = group
        padded[index, :len(group), XYZ] = 1.
    return torch.as_tensor(padded, device=device)


@torch.inference_mode()
def estimate(groups: list, sensor_m: np.ndarray, cfg: Settings, device: str) -> List[Detection]:
    """@brief 单次批量比较球面、竖直圆柱侧面与盒状支持，稀疏簇保守回退。
    @param groups 当前帧的点簇列表（世界系米）。
    @param sensor_m 与点云同戳的雷达位置（世界系米）。
    @param cfg 几何估计开关和先验。
    @param device 计算设备。
    @return 与输入同序的检测，曲面退化时使用可见边界先验。
    """
    if not cfg.use_geometry:
        return [Detection(group, group.mean(axis=0), False) for group in groups]
    results = []
    for start in range(0, len(groups), MAX_BATCH):
        section = groups[start:start + MAX_BATCH]
        values = fit_batch(section, device)
        valid = values[:, :, XYZ:]
        points = values[:, :, :XYZ]
        centroid = points.sum(1, keepdim=True) / valid.sum(1, keepdim=True)
        offset = (points - centroid) * valid
        spheres, is_sphere = radial(offset, valid, cfg)
        cylinders, is_cylinder = radial(offset[:, :, PLANAR], valid, cfg)

        # 空间球面优先于水平圆拟合。圆柱高度只从可见上下界估计。
        for index, group in enumerate(section):
            center = box_center(group, sensor_m, cfg)
            if is_sphere[index]:
                center = group.mean(axis=0) + spheres[index]
            elif is_cylinder[index]:
                center[PLANAR] = group[:, PLANAR].mean(axis=0) + cylinders[index]
            fitted = bool(is_sphere[index] or is_cylinder[index])
            results.append(Detection(group, center, fitted, bool(is_sphere[index])))
    return results
