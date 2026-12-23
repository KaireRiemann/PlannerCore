"""单独测量端点前端的资源开销，并检查静态误报与点位扰动。"""
import argparse
import json
from pathlib import Path
from time import perf_counter_ns

import numpy as np
import torch

from scene_metrics import ENVIRONMENTS, load
from perdictor.frontend.detector import Detector, Settings
from perdictor.simulation.evaluation import match
from perdictor.simulation.rays import arena, render
from perdictor.simulation.scene import EVALUATION_FRAMES, LENGTH, ORIGIN_M, WARMUP, generate

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results/cloud"
FOREST = ROOT / "../../../Mapping_ws/runs/forest/lidar3/forest.bag"
JITTER_M = .02
SEED = 2301
NS_PER_MS = 1e6


def prepare(path: Path):
    """@brief 仅在带 rosbag 的系统 Python 中提取初始世界系背景。
    @param path 准备输出的临时 npz，不覆盖原录包。
    """
    from perdictor.io.scene import scans
    np.savez_compressed(path, **{str(index): scan for index, scan in enumerate(scans(FOREST))})


def time_trial(background: list, report: dict, device: str, noise_m: float, static: bool) -> dict:
    """@brief 考察同一轨迹下设备耗时、中心误差及误候选，未读入网络或地图。
    @param background 同帧静态点列，单位米。
    @param report 对照真值，仅用于评估。
    @param device 前端设备。
    @param noise_m 每轴独立高斯扰动标准差（米），包括背景标定。
    @param static 为真时移除所有物体测静态误报。
    @return 分位耗时、匹配、位置误差和额外候选，静态组不计算位置误差。
    """
    detector = Detector(Settings(), device)
    rng = np.random.default_rng(SEED)
    elapsed_ms = []
    errors = []
    extra = 0
    for episode, run in enumerate(report["runs"]):
        objects = [] if static else generate(SEED, episode)
        for row, base in zip(run["frames"], background):
            frame = row["frame"]
            points = render(base, objects if frame >= 0 else [], frame).points_m.astype(np.float32)
            if noise_m:
                points += rng.normal(0., noise_m, size=points.shape).astype(np.float32)

            # 不计点云生成、评估和 ROS 通信，强制等待设备完成。
            start_ns = perf_counter_ns()
            positions = detector.update(row["stamp_ns"], points, ORIGIN_M)
            if device == "cuda":
                torch.cuda.synchronize()
            delay = (perf_counter_ns() - start_ns) / NS_PER_MS
            if not 0 <= frame < EVALUATION_FRAMES:
                continue
            elapsed_ms.append(delay)
            candidates = [dict(center=value) for value in positions.values()]
            pairs = {} if static else match(run["objects"], frame, candidates)
            extra += len(positions) - len(pairs)
            for obj in objects:
                if obj.identity in pairs:
                    errors.append(np.linalg.norm(pairs[obj.identity]["center"] - obj.centers_m[frame]))
    return dict(extra=extra, frames=len(elapsed_ms), matched=len(errors),
                center_m=float(np.mean(errors)) if errors else None,
                elapsed_ms={p: float(np.percentile(elapsed_ms, p)) for p in (50, 95, 99)})


def main():
    """@brief 支持 ROS 系统 Python 导出背景与独立 CUDA 环境下的纯核测量。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("path", type=Path)
    parser.add_argument("--prepare", action="store_true")
    args = parser.parse_args()
    if args.prepare:
        prepare(args.path)
        return
    torch.set_num_threads(1)
    results = {}
    with np.load(args.path) as archive:
        forest = [archive[str(index)] for index in range(WARMUP)]
    for env in ENVIRONMENTS:
        background = [arena(i) if env == "arena" else forest[i % WARMUP] for i in range(WARMUP + LENGTH)]
        report = load(RESULTS / f"{env}_adaptive.json.gz")
        results[env] = {device: time_trial(background, report, device, 0., False) for device in ("cpu", "cuda")}
        results[env]["noise"] = time_trial(background, report, "cuda", JITTER_M, False)
        results[env]["static"] = time_trial(background, report, "cuda", 0., True)
        results[env]["static_noise"] = time_trial(background, report, "cuda", JITTER_M, True)
    (RESULTS / "stress.json").write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
