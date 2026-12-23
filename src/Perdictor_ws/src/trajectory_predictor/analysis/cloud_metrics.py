"""核对 ROS 回放输入、逐帧跟踪与预测误差，保留漏检分母。"""
import argparse
import json
from pathlib import Path

import numpy as np

from scene_metrics import ENVIRONMENTS, inputs, load
from perdictor.simulation.evaluation import collect, evaluate, summary
from perdictor.simulation.scene import EVALUATION_FRAMES, SHAPES

OUTPUT = Path(__file__).resolve().parents[1] / "results" / "cloud"
MAIN_SEED = 2301
CHECK_SEED = 92173
PRIMARY = ("baseline", "raw")
VARIANTS = (*PRIMARY, "centroid", "geometry", "cv", "direct", "residual")
NS_PER_MS = 1e6


def read(root: Path, seed: int, variant: str, environment: str) -> list:
    """@brief 读取指定配置的原始回放，拒绝参数与文件名不一致的记录。
    @param root 原始结果目录。
    @param seed 随机场景种子。
    @param variant 前端消融或预测方法。
    @param environment 场地名称。
    @return 每场原始时间序列，不做目标过滤。
    """
    mode = variant if variant in ("cv", "direct", "residual") else "adaptive"
    report = load(root / f"f{seed}-{variant}-{environment}-{mode}.json.gz")
    settings = report["settings"]
    expected = dict(seed=seed, mode=mode, environment=environment, device="cuda",
                    geometry=variant != "centroid", fusion=variant not in ("centroid", "geometry"),
                    frontend="mapping" if variant == "baseline" else "cloud")
    if any(settings[key] != value for key, value in expected.items()):
        raise ValueError(settings)
    if len(report["runs"]) != settings["episodes"]:
        raise ValueError("Incomplete run")
    return report["runs"]


def scan_keys(runs: list) -> list:
    """@brief 提取世界轨迹与每帧 ROS 点云的校验序列。
    @param runs 同一环境下各场运行记录。
    @return 可比较的真值、采样戳、回波数量和点云数据 CRC32。
    """
    return [dict(objects=run["objects"], frames=[
        dict(stamp=row["stamp_ns"], echoes=row["echoes"], crc32=row["cloud_crc32"])
        for row in run["frames"]]) for run in runs]


def interruptions(runs: list) -> dict:
    """@brief 统计首次至末次匹配之间的连续丢失段，单列无观测首尾和空轨迹。
    @param runs 全部场次，按时间排序。
    @return 内部失联段数、最长内部失联帧数和完全无匹配轨迹数。
    """
    gaps = []
    unseen = 0
    for run in runs:
        samples = collect(run, "mapping")
        present = np.array([sample.error_m is not None for sample in samples])
        for visible in present.reshape(EVALUATION_FRAMES, len(SHAPES)).T:
            indices = np.flatnonzero(visible)
            unseen += int(not len(indices))
            breaks = np.diff(indices) - 1
            gaps.extend(breaks[breaks > 0].tolist())
    return dict(gaps=len(gaps), longest=max(gaps, default=0), unseen=unseen)


def compare(before: list, after: list) -> dict:
    """@brief 对同目标同一采样时刻统计两侧共有样本、恢复量和回退量。
    @param before 旧链路全部场次。
    @param after 新链路全部场次，已验证真值顺序及点云一致。
    @return 不含缺测填补的配对结果，误差单位米。
    """
    old = [sample for run in before for sample in collect(run, "mapping")]
    new = [sample for run in after for sample in collect(run, "mapping")]
    common = [index for index, (left, right) in enumerate(zip(old, new))
              if left.error_m is not None and right.error_m is not None]
    return dict(old=summary([old[index] for index in common]), new=summary([new[index] for index in common]),
                gained=sum(item.error_m is not None for item in new) - len(common),
                lost=sum(item.error_m is not None for item in old) - len(common))


def measure(root: Path, seed: int, environment: str) -> dict:
    """@brief 对照历史记录，并拒绝任何组间点云不一致的比较。
    @param root 双分支逐帧记录目录。
    @param seed 主试验或额外复核种子。
    @param environment 开阔或森林场地。
    @return 等输入对照、分组误差和实测通信等待时长。
    """
    reports = {}
    reference = read(root, seed, "baseline", environment)
    main = read(root, seed, "raw", environment)
    if seed == MAIN_SEED:
        historical = load(OUTPUT.parent / "random" / f"{environment}_adaptive.json.gz")["runs"]
        for old, current in zip(historical, reference):
            if [row["mapping"] for row in old["frames"]] != [row["mapping"] for row in current["frames"]]:
                raise ValueError("Old forecast changed")

    # 检查模型对照只切换预测器，不引入观测差异。
    for variant in VARIANTS if seed == MAIN_SEED else PRIMARY:
        runs = read(root, seed, variant, environment)
        if scan_keys(runs) != scan_keys(reference):
            raise ValueError("Mismatched scan sequence")
        if variant in ("cv", "direct", "residual") and inputs(runs) != inputs(main):
            raise ValueError("Mismatched target observations")
        result = evaluate(runs, "mapping")
        result.update(interruptions(runs))
        elapsed = [row["elapsed_ns"] / NS_PER_MS for run in runs for row in run["frames"]
                   if 0 <= row["frame"] < EVALUATION_FRAMES]
        result["ros_wait_ms"] = {percent: float(np.percentile(elapsed, percent)) for percent in (50, 95, 99)}
        reports[variant] = result
    reports["paired"] = compare(reference, main)
    return reports


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("traces", type=Path)
    args = parser.parse_args()
    scores = {key: {env: measure(args.traces, key, env) for env in ENVIRONMENTS}
              for key in (MAIN_SEED, CHECK_SEED)}
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "benchmark.json").write_text(json.dumps(scores, indent=2, allow_nan=False) + "\n")
