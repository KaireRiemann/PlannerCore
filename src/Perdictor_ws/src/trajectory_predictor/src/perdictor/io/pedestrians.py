"""只读取 Social GAN 发布的 ETH 留出划分，无需解压或执行第三方代码。"""
from pathlib import Path
from zipfile import ZipFile

import numpy as np
import torch

from perdictor.core.model import HISTORY, HORIZON, PEDESTRIAN_STEP_S, XYZ, History, Samples

FRAME, PERSON, EAST, NORTH = range(4)
FRAME_STRIDE = 10
WINDOW = HISTORY + HORIZON


def windows(rows: np.ndarray) -> np.ndarray:
    """@brief 在单一场景、单一行人内构造滑窗，拒绝跨缺帧插值。
    @param rows 四列原始帧号、目标编号及平面位置（米）。
    @return 连续窗口（三维米制，平面外坐标补零）。无窗口时返回空集合。
    """
    if rows.ndim != 2 or rows.shape[1] != NORTH + 1 or not np.isfinite(rows).all():
        raise ValueError("Invalid SGAN rows")
    tracks = []
    for person in np.unique(rows[:, PERSON]):
        track = rows[rows[:, PERSON] == person]
        track = track[np.argsort(track[:, FRAME])]
        if len(track) < WINDOW:
            continue

        # 划分按文件完成，不能将不同录像中相同编号的目标拼接。
        blocks = np.lib.stride_tricks.sliding_window_view(track, WINDOW, axis=0).swapaxes(1, 2)
        continuous = (np.diff(blocks[:, :, FRAME], axis=1) == FRAME_STRIDE).all(axis=1)
        tracks.append(blocks[continuous, :, EAST:NORTH + 1])
    if not tracks:
        return np.empty((0, WINDOW, XYZ), dtype=np.float32)
    return np.pad(np.concatenate(tracks), ((0, 0), (0, 0), (0, 1))).astype(np.float32)


def pedestrians(path: Path, split: str) -> Samples:
    """@brief 读取 ETH 留出实验的官方文件划分，允许单个行人。
    @param path 原始 datasets.zip 路径。
    @param split train、val 或 test。
    @return 2.5 Hz 历史与未来，文件缺失或损坏时抛出异常。
    """
    if split not in ("train", "val", "test"):
        raise ValueError(split)
    with ZipFile(path) as archive:
        files = sorted(name for name in archive.namelist()
                       if name.startswith(f"datasets/eth/{split}/") and name.endswith(".txt"))
        tracks = [windows(np.loadtxt(archive.open(name))) for name in files]
    if not tracks:
        raise ValueError("Missing ETH split")

    # 预测使用数据集的原始采样周期，不对真值做高频插值。
    points = torch.from_numpy(np.concatenate(tracks))
    times = torch.arange(1 - HISTORY, 1) * PEDESTRIAN_STEP_S
    seen = torch.ones(len(points), HISTORY, dtype=torch.bool)
    history = History(points[:, :HISTORY], times.expand_as(seen), seen)
    return Samples(history, points[:, HISTORY:], PEDESTRIAN_STEP_S)
