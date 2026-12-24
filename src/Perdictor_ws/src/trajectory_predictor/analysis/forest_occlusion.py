"""仅在离线评估时使用场景几何，区分遮挡和没有采样方向的零回波。"""
import argparse
import json
from pathlib import Path
import zlib

import numpy as np

from cloud_video import bodies
from recovery_metrics import (
    CHECK_SEED, LONG_GAP, MAIN_SEED, OUTPUT, PRIMARY, checked, events, event_score, timeline, verify,
)
from scene_view import BAG
from perdictor.io.scene import flight_scans
from perdictor.simulation.flight import FOREST_CYCLE
from perdictor.simulation.rays import entry, render
from perdictor.simulation.scene import EVALUATION_FRAMES, WARMUP


def blocked_mask(run: dict, scans: list) -> np.ndarray:
    """@brief 只在零回波时检查延长当前扫描方向能否穿过真值物体。
    @param run 由 ROS 保存的单场森林实验。
    @param scans 静态森林的世界系点云和光心，含预热。
    @return 目标行、时刻列的布尔阵，真表示该帧有光束对准但首交属于其它表面。
    """
    objects = bodies(run)
    blocked = np.zeros((len(objects), EVALUATION_FRAMES), dtype=bool)
    for frame, row in enumerate(run["frames"][WARMUP:WARMUP + EVALUATION_FRAMES]):
        view = scans[WARMUP + frame % FOREST_CYCLE]
        sensor_m = np.asarray(row["origin_m"])
        result = render(view.points_m, objects, frame, sensor_m)
        if zlib.crc32(result.points_m.astype("<f4").tobytes()) != row["cloud_crc32"]:
            raise ValueError("Occlusion replay differs from recorded input")

        # 首交为背景或别的动态目标时，忽略射程上限可还原被挡的采样方向。
        rays = view.points_m - sensor_m
        for target, body in enumerate(objects):
            if result.counts[body.identity] != row["echoes"][str(body.identity)]:
                raise ValueError("Echo counts differ")
            if not result.counts[body.identity]:
                candidates = entry(body, frame, rays, sensor_m)
                blocked[target, frame] = np.isfinite(candidates).any()
    return blocked


def confirmed(gap: dict, blocked: np.ndarray) -> bool:
    """@brief 排除混有扫描空洞的失联区间。
    @param gap 含真值行号、起点与长度的零回波事件。
    @param blocked 对应场次的遮挡标注。
    @return 每一帧均有被挡方向时为真。
    """
    start = gap["start"]
    return bool(blocked[gap["target"], start:start + gap["frames"]].all())


def audit(root: Path, seed: int, scans: list) -> dict:
    """@brief 在统一的几何遮挡事件上评估保号，额外固定失联前的共同跟踪集合。
    @param root 完整 ROS 输出路径。
    @param seed 障碍物随机种子。
    @param scans 复用同一背景与飞行周期的静态扫描。
    @return 零回波分解、全遮挡事件统计和共同进入的长短事件统计。
    """
    previous, current = [checked(root, seed, "forest", name) for name in PRIMARY]
    verify(previous, current)
    pairs = []
    zero = 0
    covered = 0
    for old, new in zip(previous, current):
        blocked = blocked_mask(old, scans)
        covered += int(blocked.sum())
        tracks = timeline(old)
        zero += sum(track["echoes"].count(0) for track in tracks)
        pairs.extend((left, right) for left, right in zip(events(tracks), events(timeline(new)))
                     if confirmed(left, blocked))

    # 双方采用同一真值事件编号。长段仍要求紧邻两侧在短窗口内匹配。
    report = dict(zero=zero, covered=covered, unsampled=zero - covered)
    common = [(old, new) for old, new in pairs if old["tracked"] and new["tracked"]]
    for name, index in zip(PRIMARY, range(len(PRIMARY))):
        group = [pair[index] for pair in pairs]
        shared = [pair[index] for pair in common]
        report[name] = dict(all=event_score(group), common=event_score(shared),
                            long=event_score([item for item in group if item["frames"] >= LONG_GAP]),
                            common_long=event_score([item for item in shared if item["frames"] >= LONG_GAP]))
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    options = parser.parse_args()
    background = flight_scans(BAG)
    data = {seed: audit(options.root, seed, background) for seed in (MAIN_SEED, CHECK_SEED)}
    (OUTPUT / "occlusion.json").write_text(json.dumps(data, indent=2) + "\n")
