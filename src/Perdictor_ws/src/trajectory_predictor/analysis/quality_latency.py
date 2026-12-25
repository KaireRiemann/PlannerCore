"""同进程串行计时，包含主机回传，独立于 ROS 通信与视频生成。"""
import argparse
import json
import time

import numpy as np
import torch

from flight_stress import replay, NS_PER_MS
from flight_metrics import OUTPUT as FLIGHT
from scene_metrics import ENVIRONMENTS, load
from perdictor.core.model import SENSOR_STEP_S
from perdictor.core.tracking import Tracking
from perdictor.frontend.recovery import Recovery, RecoveryDetector, Settings, Visibility
from perdictor.io.checkpoint import load_center, load_model, load_patch, load_quality, load_sparse
from perdictor.runtime.stream import Stream
from perdictor.runtime.quality_stream import QualityStream
from perdictor.simulation.scene import EVALUATION_FRAMES, WARMUP

WEIGHTS = FLIGHT.parents[1] / "weights"
OUTPUT = FLIGHT.parent / "quality"
TAIL = .95


def stats(values_ms: list) -> dict:
    """@brief 汇总单次耗时分布，不对分段分位数求和。
    @param values_ms 各动态帧耗时，毫秒。
    @return 样本数、中位数、尾部耗时与超过传感器周期的帧数。
    """
    values = np.asarray(values_ms)
    return dict(count=len(values), median_ms=float(np.median(values)), p95_ms=float(np.quantile(values, TAIL)),
                over_period=int((values > SENSOR_STEP_S * 1000).sum()))


def clock_ns(device: str) -> int:
    """@brief 等待指定设备完成当前工作，确保测量包含异步操作。
    @param device cpu 或 cuda。
    @return 单调主机时钟纳秒数。
    """
    if device == "cuda":
        torch.cuda.synchronize()
    return time.perf_counter_ns()


def measure(frames: list, device: str, full: bool) -> dict:
    """@brief 复用同一传感器输入，每路独立冷启动并剔除前端静态预热。
    @param frames 已校验点云、位姿与时间戳。
    @param device 单一计算设备。
    @param full 是否同时启用质量、筛选与校正。
    @return 前端、预测和整帧统计，包含无目标时刻。
    """
    policy = Recovery(accumulate=True, imm=True, reidentify=True)
    tracker = RecoveryDetector(Settings(), Visibility(), policy, load_patch(WEIGHTS / "temporal_patch.pt"),
                               device, load_sparse(WEIGHTS / "sparse.pt"))
    model = load_model(WEIGHTS / "synthetic_adaptive.pt", "adaptive", SENSOR_STEP_S).to(device)
    if full:
        stream = QualityStream(Tracking(), model, device, load_quality(WEIGHTS / "quality.pt").to(device),
                               True, True, load_center(WEIGHTS / "center.pt").to(device))
    else:
        stream = Stream(Tracking(), model, device)

    frontend_ms = []
    prediction_ms = []
    total_ms = []
    for row in frames:
        stamp_ns = row["stamp_ns"]
        start_ns = clock_ns(device)
        targets = tracker.update(stamp_ns, row["points"], row["sensor"])
        evidence = tracker.evidence(targets, row["sensor"])
        ready_ns = clock_ns(device)
        if full:
            stream.update_quality(stamp_ns, targets, evidence)
        else:
            stream.update(stamp_ns, targets)
        end_ns = clock_ns(device)

        # 统计完整的动态窗口，首个有目标帧的推理初始化开销同样保留。
        if row["frame"] >= 0:
            frontend_ms.append((ready_ns - start_ns) / NS_PER_MS)
            prediction_ms.append((end_ns - ready_ns) / NS_PER_MS)
            total_ms.append((end_ns - start_ns) / NS_PER_MS)
    return dict(frontend=stats(frontend_ms), prediction=stats(prediction_ms), total=stats(total_ms))


def main():
    """@brief 依次运行单线程 CPU 和 CUDA，归档设备、版本和整帧计时。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("scans")
    args = parser.parse_args()
    torch.set_num_threads(1)
    result = dict(gpu=torch.cuda.get_device_name(), torch=torch.__version__)
    with np.load(args.scans) as source:
        for env in ENVIRONMENTS:
            run = load(OUTPUT / f"{env}_baseline.json.gz")["runs"][0]
            points = [source[f"{env}_{index}"] for index in range(WARMUP + EVALUATION_FRAMES)]
            frames = replay(run, points, False)
            result[env] = {device: dict(baseline=measure(frames, device, False), full=measure(frames, device, True))
                           for device in ("cpu", "cuda")}
    (OUTPUT / "latency.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
