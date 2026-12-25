"""串行比较前端耗时和独立配准误差，冻结整帧回波归属与真值。"""
import argparse
import json
import time
import zlib

import numpy as np
import torch

from flight_metrics import OUTPUT
from scene_metrics import ENVIRONMENTS, load
from perdictor.frontend.detector import Detector, ViewChanged
from perdictor.frontend.types import Settings
from perdictor.frontend.recovery import Recovery, RecoveryDetector
from perdictor.io.checkpoint import load_patch, load_sparse
from perdictor.frontend.visibility import Visibility
from perdictor.simulation.evaluation import visible_match
from perdictor.simulation.flight import FOREST_CYCLE
from perdictor.simulation.rays import render, arena
from perdictor.simulation.scene import EVALUATION_FRAMES, WARMUP, Obstacle, XYZ

POSITION_STD_M = .02
YAW_STD_RAD = np.deg2rad(.3)
SEED = 1192
NS_PER_MS = 1e6


def prepare(background):
    """@brief 在 Noetic 系统 Python 中提取同一飞行背景供 CUDA 环境复用。
    @param background 输出归档路径。
    """
    from perdictor.io.scene import flight_scans
    from scene_view import BAG

    forest = {str(index): view.points_m for index, view in enumerate(flight_scans(BAG))}
    # 使用与 ROS 发布端相同的 NumPy 构造原始字节，避免不同数学库三角函数舍入差异。
    scans = {}
    for env in ENVIRONMENTS:
        run = load(OUTPUT / f"{env}_mobile.json.gz")["runs"][0]
        source = forest if env == "forest" else {}
        for index, row in enumerate(run["frames"][:WARMUP + EVALUATION_FRAMES]):
            frame = row["frame"]
            origin = np.asarray(row["origin_m"])
            if source:
                slot = index if frame < 0 else WARMUP + frame % FOREST_CYCLE
                points = source[str(slot)]
            else:
                points = arena(index, origin, row["yaw_rad"])
            objects = [Obstacle(body["id"], body["shape"], body["motion"], np.array(body["half"]),
                                np.array(body["centers"])) for body in run["objects"]]
            scan = render(points, objects if frame >= 0 else [], frame, origin)
            scans[f"{env}_{index}"] = scan.points_m.astype("<f4")
    np.savez(background, **scans)


def replay(run: dict, scans: list, noise: bool) -> list:
    """@brief 先校验无噪声字节，再对点和光心注入同一刚体误差。
    @param run 单场世界系真值与时间戳。
    @param scans 同一时轴的世界系点云序列（米）。
    @param noise 是否施加独立逐帧位姿误差。
    @return 含实测回波和带误差光心的逐帧记录，仅限离线评估。
    """
    rng = np.random.default_rng(SEED)
    frames = []
    for index, row in enumerate(run["frames"][:WARMUP + EVALUATION_FRAMES]):
        origin = np.array(row["origin_m"])
        points = scans[index]
        if zlib.crc32(points.tobytes()) != row["cloud_crc32"]:
            raise ValueError("Scan checksum mismatch")

        # 只改变配准结果，传感器的模拟观测和遮挡不变。
        if noise:
            angle = rng.normal(scale=YAW_STD_RAD)
            cosine, sine = np.cos(angle), np.sin(angle)
            rotation = np.array([[cosine, -sine, 0.], [sine, cosine, 0.], [0., 0., 1.]])
            relative = points - origin
            origin = origin + rng.normal(scale=POSITION_STD_M, size=XYZ)
            points = relative @ rotation.T + origin
        frames.append(dict(row, sensor=origin, points=points.astype(np.float64)))
    return frames


def check(objects: list, frames: list, device: str, fixed: bool, learned: bool = False, sparse: bool = False) -> dict:
    """@brief 仅计单线程检测器调用，包含主机返回，不计 ROS 和预测。
    @param objects 当前场次三维真值。
    @param frames 有序测量列表。
    @param device cpu 或 cuda。
    @param fixed 是否运行原始固定视点负对照。
    @param learned 是否使用时序点簇分类和遮挡恢复。
    @param sparse 是否启用跨帧累积和多模型重关联。
    @return 拒绝帧数、匹配计数、额外候选和耗时分位数（毫秒）。
    """
    if learned:
        model = load_patch(OUTPUT.parents[1] / "weights/temporal_patch.pt")
        policy = Recovery(accumulate=sparse, imm=sparse, reidentify=sparse)
        refiner = load_sparse(OUTPUT.parents[1] / "weights/sparse.pt") if sparse else None
        tracker = RecoveryDetector(Settings(), Visibility(), policy, model, device, refiner)
    else:
        tracker = Detector(Settings(), device, None if fixed else Visibility())
    matched = extra = rejected = 0
    elapsed_ms = []
    for row in frames:
        start = time.perf_counter_ns()
        try:
            result = tracker.update(row["stamp_ns"], row["points"], row["sensor"])
        except ViewChanged:
            rejected += int(row["frame"] >= 0)
            continue
        if device == "cuda":
            torch.cuda.synchronize()
        if row["frame"] < 0:
            continue

        elapsed_ms.append((time.perf_counter_ns() - start) / NS_PER_MS)
        predicted = [dict(id=key, center=center) for key, center in result.items()]
        assignment = visible_match(objects, dict(row, mapping=dict(observed=predicted)))
        matched += len(assignment)
        extra += len(result) - len(assignment)
    timing = {p: float(np.percentile(elapsed_ms, p)) for p in (50, 95)} if elapsed_ms else {}
    return dict(rejected=rejected, matched=matched, extra=extra, ms=timing)


def measure(background, recovery: bool, sparse: bool = False):
    """@brief 固定首场单独串行测量，重复使用同一批雷达数据。
    @param background 系统解释器提取的背景归档路径。
    @param recovery 为真时同时复测部署的重捕获前端。
    @param sparse 对照上版重捕获和新稀疏目标链路。
    """
    torch.set_num_threads(1)
    report = {}
    with np.load(background) as archive:
        clouds = dict(archive)
    for env in ENVIRONMENTS:
        run = load(OUTPUT / f"{env}_mobile.json.gz")["runs"][0]
        source = [clouds[f"{env}_{index}"] for index in range(WARMUP + EVALUATION_FRAMES)]
        clean = replay(run, source, False)
        noisy = replay(run, source, True)
        objects = run["objects"]
        report[env] = dict(fixed=check(objects, clean, "cpu", True),
                           cpu=check(objects, clean, "cpu", False),
                           cuda=check(objects, clean, "cuda", False),
                           jitter=check(objects, noisy, "cuda", False))
        if recovery or sparse:
            report[env].update(full_cpu=check(objects, clean, "cpu", False, True),
                               full_cuda=check(objects, clean, "cuda", False, True),
                               full_jitter=check(objects, noisy, "cuda", False, True))
        if sparse:
            report[env].update(sparse_cpu=check(objects, clean, "cpu", False, True, True),
                               sparse_cuda=check(objects, clean, "cuda", False, True, True),
                               sparse_jitter=check(objects, noisy, "cuda", False, True, True))
    folder = OUTPUT.parent / "recovery" if recovery else OUTPUT
    if sparse:
        folder = OUTPUT.parent / "sparse"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "stress.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("background")
    parser.add_argument("--prepare", action="store_true")
    parser.add_argument("--recovery", action="store_true")
    parser.add_argument("--sparse", action="store_true")
    args = parser.parse_args()
    if args.prepare:
        prepare(args.background)
    else:
        measure(args.background, args.recovery, args.sparse)
