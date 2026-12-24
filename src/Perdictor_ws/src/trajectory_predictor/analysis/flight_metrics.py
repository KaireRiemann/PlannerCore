"""移动视点对照，按目标有回波条件约束分配，保留全部真值分母。"""
import argparse
from collections import Counter
import json
from pathlib import Path
import shutil

import numpy as np

from cloud_metrics import MAIN_SEED, CHECK_SEED, NS_PER_MS, scan_keys
from scene_metrics import ENVIRONMENTS, inputs, load
from perdictor.simulation.evaluation import collect, evaluate, summary
from perdictor.simulation.scene import BALANCED_RUNS, EVALUATION_FRAMES, LENGTH, WARMUP, SHAPES

OUTPUT = Path(__file__).resolve().parents[1] / "results" / "flight"
PRIMARY = ("mapping", "mobile")
DETECTORS = (*PRIMARY, "depth")
NETWORKS = ("cv", "direct", "residual")


def read(root: Path, seed: int, env: str, variant: str) -> list:
    """@brief 检查飞行模式、独立场景数和时轴，拒绝混用固定视点回放。
    @param root ROS 原始结果目录。
    @param seed 随机种子。
    @param env 环境名。
    @param variant 算法标识，可带空场后缀。
    @return 完整的场次列表，设置不符抛异常。
    """
    report = load(root / f"{seed}-{env}-{variant}.json.gz")
    cfg = report["settings"]
    empty = variant.endswith("-empty")
    mapping = variant.startswith("mapping")
    count = 1 if empty else BALANCED_RUNS
    expected = dict(seed=seed, environment=env, episodes=count, empty=empty, device="cuda",
                    flight=True, frontend="mapping" if mapping else "cloud",
                    mode=variant if variant in NETWORKS else "adaptive", fusion=True, geometry=True)
    if not mapping:
        expected.update(mobile=True, consistency=not variant.startswith("depth"))
    if any(cfg[key] != value for key, value in expected.items()) or len(report["runs"]) != count:
        raise ValueError(cfg)
    for run in report["runs"]:
        if [row["frame"] for row in run["frames"]] != list(range(-WARMUP, LENGTH)):
            raise ValueError("Incomplete episode")
        if len(run["objects"]) != (0 if empty else len(SHAPES)):
            raise ValueError("Unexpected object count")
    return report["runs"]


def verify(reference: list, runs: list):
    """@brief 按字节校验值、轨迹、光心与航向验证全部可比输入。
    @param reference 基准场次。
    @param runs 待校验场次，不一致时抛错。
    """
    if scan_keys(reference) != scan_keys(runs):
        raise ValueError("Scans or truth changed")
    for before, after in zip(reference, runs):
        for left, right in zip(before["frames"], after["frames"]):
            if left["origin_m"] != right["origin_m"] or left["yaw_rad"] != right["yaw_rad"]:
                raise ValueError("Flight path changed")


def score(runs: list) -> dict:
    """@brief 同时测量可见目标召回、全体覆盖、预报误差和重复中断。
    @param runs 当前链路的同一组回放。
    @return 按场景汇总的数量、米制误差和毫秒等待时长。
    """
    result = evaluate(runs, "mapping", require_echo=True)
    samples = [item for run in runs for item in collect(run, "mapping", require_echo=True)]
    result["has_echo"] = summary([item for item in samples if item.echoes])
    result["miss_by_echo"] = Counter("none" if item.echoes == 0 else "visible"
                                     for item in samples if item.error_m is None)
    result["geometric_only"] = evaluate(runs, "mapping")["matched_without_echo"]

    # 仅统计首次与末次匹配之间的空段，未起跟与初次检出延迟分开。
    present = np.array([item.error_m is not None for item in samples])
    mask = present.reshape(len(runs), EVALUATION_FRAMES, len(SHAPES))
    breaks = []
    unseen = 0
    for row in mask.transpose(0, 2, 1).reshape(-1, EVALUATION_FRAMES):
        seen = np.flatnonzero(row)
        unseen += int(not len(seen))
        gaps = np.diff(seen) - 1
        breaks.extend(gaps[gaps > 0].tolist())
    result.update(gaps=len(breaks), unseen=unseen, longest_gap_frames=max(breaks, default=0))

    frames = [row for run in runs for row in run["frames"] if 0 <= row["frame"] < EVALUATION_FRAMES]
    result["published"] = Counter(item["method"] for row in frames for item in row["mapping"]["observed"])
    elapsed = [row["elapsed_ns"] / NS_PER_MS for row in frames]
    result["wait_ms"] = {key: float(np.percentile(elapsed, key)) for key in (50, 95, 99)}
    return result


def measure(root: Path, seed: int, env: str) -> dict:
    """@brief 以同帧同目标的条件误差对比向前追溯可比性，预报分支强制共用实测中心。
    @param root 输入目录。
    @param seed 场景种子。
    @param env 环境标识。
    @return 各链路指标和共同检出子集。
    """
    reference = read(root, seed, env, "mapping")
    mobile = read(root, seed, env, "mobile")
    output = {}
    for variant in (*DETECTORS, *NETWORKS) if seed == MAIN_SEED else PRIMARY:
        runs = read(root, seed, env, variant)
        verify(reference, runs)
        if variant in NETWORKS and inputs(runs) != inputs(mobile):
            raise ValueError("Different observed trajectories")
        output[variant] = score(runs)

    # 共同样本只依据当前实测匹配，禁止依据未来路径优劣筛选。
    old = [item for run in reference for item in collect(run, "mapping", True)]
    new = [item for run in mobile for item in collect(run, "mapping", True)]
    common = [index for index, (left, right) in enumerate(zip(old, new))
              if left.error_m is not None and right.error_m is not None]
    output["paired"] = dict(mapping=summary([old[index] for index in common]),
                            mobile=summary([new[index] for index in common]))
    output["oracle"] = evaluate(mobile, "oracle")
    return output


def main():
    """@brief 验证全套对照后保存双种子报告和生成视频所需的四份原始轨迹。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    root = parser.parse_args().root
    report = {seed: {env: measure(root, seed, env) for env in ENVIRONMENTS}
              for seed in (MAIN_SEED, CHECK_SEED)}
    report["empty"] = {}
    for env in ENVIRONMENTS:
        reference = read(root, MAIN_SEED, env, "mapping-empty")
        report["empty"][env] = {}
        for tag in DETECTORS:
            runs = read(root, MAIN_SEED, env, tag + "-empty")
            verify(reference, runs)
            records = [row["mapping"] for run in runs for row in run["frames"]
                       if 0 <= row["frame"] < EVALUATION_FRAMES]
            report["empty"][env][tag] = dict(frames=len(records),
                                             candidates=sum(len(row["observed"]) for row in records),
                                             affected=sum(bool(row["observed"]) for row in records))

    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "benchmark.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    for env in ENVIRONMENTS:
        for tag in PRIMARY:
            shutil.copyfile(root / f"{MAIN_SEED}-{env}-{tag}.json.gz", OUTPUT / f"{env}_{tag}.json.gz")


if __name__ == "__main__":
    main()
