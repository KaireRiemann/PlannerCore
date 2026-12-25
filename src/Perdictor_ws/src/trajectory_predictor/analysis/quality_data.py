"""把独立仿真轨迹通过实际稀疏检测器，生成质量网络训练和校准样本。"""
import argparse
from pathlib import Path

import numpy as np
import torch
from scipy.spatial import cKDTree

from train_patch import ROOT, DEVICE, STEP_NS, View, background, jitter
from perdictor.core.evidence import QualityWindow
from perdictor.core.model import XYZ, HORIZON
from perdictor.core.tracking import Tracking
from perdictor.frontend.recovery import Recovery, RecoveryDetector, Settings, Visibility
from perdictor.io.checkpoint import load_patch, load_sparse
from perdictor.simulation.evaluation import match
from perdictor.simulation.flight import beside_route
from perdictor.simulation.rays import render
from perdictor.simulation.scene import BALANCED_RUNS, EVALUATION_FRAMES, WARMUP, generate

TRAIN_SEED = 63017
VALID_SEED = 63018
CALIBRATION_SEED = 63019
FOREST_CYCLES = 6
ARENA_CYCLES = 3
NOISE_PERIOD = 4
JITTER_RATIO = .5


MIN_PURITY = .5
BOUNDARY_M = 1e-5


def surface_owner(item, source: np.ndarray, background_m: np.ndarray, indices: np.ndarray,
                  bodies: dict, frame: int):
    """@brief 离线判别点簇是否主要来自同一动态实体，包括中心越界的困难正例。
    @param item 当前测量，包含参与拟合的原始点。
    @param source 加入障碍物后的无噪声世界系仿真首交点，米。
    @param background_m 原背景端点，米，点序一致。
    @param indices 将参与聚类的行映射回原始激光束。
    @param bodies 当前场次障碍物真值，仅读取当前帧。
    @param frame 当前动态采样号。
    @return 至少一半簇点属于同一目标时返回该实体，否则为空。
    """
    hits = source[indices]
    changed = np.linalg.norm(hits - background_m[indices], axis=1) > np.finfo(np.float32).eps
    for body in bodies.values():
        inside = (np.abs(hits - body.centers_m[frame]) <= body.half_m + BOUNDARY_M).all(axis=1)
        if (changed & inside).sum() >= MIN_PURITY * len(item.points_m):
            return body
    return None


def episode(detector: RecoveryDetector, seed: int, index: int, forest: list) -> dict:
    """@brief 本场只对完整未来的时刻生成标签，负例不参与轨迹损失。
    @param[in,out] detector 独立检测器，本场开始前已清空。
    @param seed 数据分区随机种子。
    @param index 场次序号，决定障碍物运动和尺寸。
    @param forest 世界系背景扫描，空列表表示开阔场。
    @return 因果历史、布尔匹配标签和相对观测锚点的未来真值，单位米。
    """
    objects = generate(seed, index)
    if forest:
        objects = beside_route(objects)
    bodies = {body.identity: body for body in objects}
    window = QualityWindow(Tracking().max_gap_s)
    rng = np.random.default_rng([seed, index])
    inputs = []
    labels = []
    targets = []
    offsets = []
    foreground = []
    for slot in range(WARMUP + EVALUATION_FRAMES):
        frame = slot - WARMUP
        stamp_ns = (slot + 1) * STEP_NS
        view = background(slot, forest)
        scan = render(view.points_m, objects if frame >= 0 else [], frame, view.origin_m)
        scale = JITTER_RATIO if seed == TRAIN_SEED and index % NOISE_PERIOD == 0 else 0.
        sensed = jitter(view, scan.points_m, scale, rng)
        points = sensed.points_m.astype("f").astype(float)
        positions = detector.update(stamp_ns, points, sensed.origin_m)
        batch = window.push(stamp_ns, positions, detector.evidence(positions, sensed.origin_m))
        if frame < 0 or not positions:
            continue

        # 匹配只在特征生成后执行，历史始终跟随实际关联 ID，包含错配与漏检。
        visible = [dict(id=body.identity, half=body.half_m, centers=body.centers_m) for body in objects
                   if scan.counts[body.identity]]
        items = [dict(id=key, center=center) for key, center in positions.items()]
        pairs = match(visible, frame, items) if visible else {}
        owners = {item["id"]: bodies[key] for key, item in pairs.items()}
        inputs.append(batch)
        tree = cKDTree(points)
        for key, center in positions.items():
            item = detector.tracks.active[key].item
            _, indices = tree.query(item.points_m)
            source = surface_owner(item, scan.points_m, view.points_m, indices, bodies, frame)
            foreground.append(source is not None)
            offsets.append(source.centers_m[frame] - center if source is not None else np.zeros(XYZ))
            labels.append(key in owners)
            path = np.zeros((HORIZON, XYZ))
            if key in owners:
                path = owners[key].centers_m[frame + 1:frame + HORIZON + 1] - center
            targets.append(path)
    return dict(features=np.concatenate(inputs), valid=np.array(labels), future_m=np.array(targets, dtype="f"),
                foreground=np.array(foreground), offset_m=np.array(offsets, dtype="f"))


def collect(background_path: Path, destination: Path, shard: int, workers: int):
    """@brief 按完整场次切分多个进程的 GPU 工作，数据分区不共享随机轨迹。
    @param background_path 录包提取的静态世界系森林扫描归档。
    @param destination 输出目录，逐场保存。
    @param shard 当前分片，从零开始。
    @param workers 分片总数，正整数。
    """
    if not 0 <= shard < workers:
        raise ValueError("Invalid shard")
    destination.mkdir(parents=True, exist_ok=True)
    with np.load(background_path) as archive:
        views = [View(origin, 0., archive[str(index)]) for index, origin in enumerate(archive["origins"])]
    patch = load_patch(ROOT / "weights/temporal_patch.pt")
    sparse = load_sparse(ROOT / "weights/sparse.pt")
    policy = Recovery(accumulate=True, imm=True, reidentify=True)

    # 分区和环境均覆盖完整的十二场平衡周期。
    for seed in (TRAIN_SEED, VALID_SEED, CALIBRATION_SEED):
        for name, scans, cycles in (("forest", views, FOREST_CYCLES), ("arena", [], ARENA_CYCLES)):
            count = BALANCED_RUNS * cycles if seed == TRAIN_SEED else BALANCED_RUNS
            for index in range(shard, count, workers):
                detector = RecoveryDetector(Settings(), Visibility(), policy, patch, DEVICE, sparse)
                record = episode(detector, seed, index, scans)
                np.savez(destination / f"{seed}-{name}-{index}.npz", **record)
                print(seed, name, index, len(record["valid"]), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("background", type=Path)
    parser.add_argument("destination", type=Path)
    parser.add_argument("--shard", type=int, default=0)
    parser.add_argument("--workers", type=int, default=1)
    args = parser.parse_args()
    torch.set_num_threads(1)
    collect(args.background, args.destination, args.shard, args.workers)
