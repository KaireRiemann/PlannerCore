"""森林第三阶段，按请求复核独立性，按唯一折线和历史轨迹帧汇总。"""
import argparse
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from compare import METRICS, ROUNDS

SHORT = ("native", "single", "multi", "trust", "single_trust", "multi_trust")
LONG = ("native_long", "multi_long", "trust_long", "multi_trust_long")
FIXED = tuple(name + "_fixed" for name in SHORT)
ARMS = ("hull", "imported", "imported_multi", *SHORT, *LONG, *FIXED)
CONTROLS = dict(native="native_coupled", single="native_analytic",
                hull="hull_coupled", imported="neutral_coupled")
IDENTITY = ("frame", "ray", "guide", "cells", "final", "fallback", "chord_m")
SIGNATURE = (*IDENTITY, "status", "best_step", "iterations", "evaluations", *METRICS, "extra_m")


def read(path: Path) -> list:
    """@brief 读取一个原始实验文件，拒绝缺列或错位。
    @param path 输入 CSV。
    @return 按标题索引的字符串行，异常中止。
    """
    with path.open() as stream:
        rows = list(csv.DictReader(stream))
    if not rows or any(None in row or None in row.values() for row in rows):
        raise ValueError(path)
    return rows


def save(path: Path, rows: list) -> None:
    """@brief 保存同构汇总表，时间沿用毫秒。
    @param path 目标 CSV。
    @param rows 带列名的记录。
    """
    with path.open("w") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def reduce_runs(rows: list, repeats: int) -> dict:
    """@brief 同任务先按轮求总时间再取中位数，非计时结果必须完全一致。
    @param rows 一个任务的重复记录。
    @param repeats 约定轮次。
    @return 每项时间为毫秒的单条任务记录，实验漂移时报错。
    """
    if sorted(int(row["round"]) for row in rows) != list(range(1, repeats + 1)):
        raise ValueError("missing rounds")
    result = rows[0].copy()
    for key in result:
        if key.endswith("_ms"):
            samples = np.array([float(row[key]) for row in rows])
            if not np.isfinite(samples).all() or samples.min() < 0:
                raise ValueError(key)
            result[key] = np.median(samples)
        elif key != "round" and any(row[key] != result[key] for row in rows):
            raise ValueError(f"unstable {key}: {result}")
    return result


def match(first: dict, second: dict, keys: tuple) -> None:
    """@brief 跨入口检查任务及确定性结果。
    @param first 本轮输出。
    @param second 对照记录。
    @param keys 必须相同的字段。
    """
    for key in keys:
        if first[key] != second[key]:
            raise ValueError(f"{key} mismatch {first} vs {second}")


def routes(root: Path, previous: Path, lidar: int) -> list:
    """@brief 验证原生独立运行及四组旧结果，再按同帧完全相同的折线去重。
    @param root 第三阶段输出目录。
    @param previous 第二阶段输出目录。
    @param lidar 录包编号。
    @return 每条唯一路线的全部实验记录，缺失请求或对照时中止。
    """
    name = f"lidar{lidar}.csv"
    old = {(row["frame"], row["ray"], row["mode"]): row
           for row in read(previous / name) if row["round"] == "1"}
    solo = {(row["frame"], row["ray"]): row for row in read(root / f"solo{lidar}.csv")}
    expected = {(str(frame), str(ray)) for frame in (10, 34, 61) for ray in range(24)}
    groups = defaultdict(lambda: defaultdict(list))
    for row in read(root / name) + read(root / f"fixed{lidar}.csv"):
        row["pipeline_ms"] = float(row["geometry_ms"]) + float(row["solve_ms"])
        groups[row["frame"], row["ray"]][row["mode"]].append(row)
    if set(groups) != expected or set(solo) != expected:
        raise ValueError("different forest requests")

    # 首个方向为第二阶段保留的代表。重复方向也逐个对照独立原生输出。
    unique = {}
    for request, group in groups.items():
        if set(group) != set(ARMS):
            raise ValueError(request)
        case = {key: reduce_runs(value, ROUNDS) for key, value in group.items()}
        match(case["native"], solo[request], SIGNATURE)
        for mode, row in case.items():
            match(row, solo[request], IDENTITY)
            if mode in FIXED and int(row["evaluations"]) > 160:
                raise ValueError("evaluation overflow")
        key = (case["native"]["frame"], case["native"]["guide"])
        if key in unique:
            continue
        for mode, control in CONTROLS.items():
            match(case[mode], old[(*request, control)], SIGNATURE)
        unique[key] = case
    return list(unique.values())


def values(rows: list, key: str) -> np.ndarray:
    """@brief 提取同量纲数值列。
    @param rows 非空任务集合。
    @param key 数值字段。
    @return 有限浮点向量，空集合或非有限值时报错。
    """
    data = np.array([float(row[key]) for row in rows])
    if not data.size or not np.isfinite(data).all():
        raise ValueError(key)
    return data


def times(rows: list, keys: tuple) -> dict:
    """@brief 计算各指标的中位数和长尾。
    @param rows 已对轮次取中位数的记录。
    @param keys 毫秒或工作量字段。
    @return 保留字段量纲的分位数。
    """
    return {f"{key}_p{level}": np.percentile(values(rows, key), level)
            for key in keys for level in (50, 95)}


def summary(cases: list, mode: str) -> dict:
    """@brief 全请求计时，保留失败。
    @param cases 唯一路径组。
    @param mode 实验名称。
    @return 成功数、计时及二阶诊断。
    """
    rows = [case[mode] for case in cases]
    result = dict(mode=mode, success=sum(row["status"] == "ok" for row in rows), tasks=len(rows))
    result.update(times(rows, ("geometry_ms", "solve_ms", "pipeline_ms", "verify_ms", "metric_ms",
                               "iterations", "evaluations", "max_rank", "rejects")))
    result["largest_rank"] = int(max(values(rows, "max_rank")))
    for key in ("multi_updates", "metric_reject", "rejects", "shrinks", "expands"):
        result[key] = int(sum(values(rows, key)))
    return result


def pair(cases: list, base: str, test: str) -> dict:
    """@brief 双成功子集上逐任务配对，余量按毫米做差，其他量按基线百分比。
    @param cases 唯一任务组。
    @param base 基线名称。
    @param test 对照名称。
    @return 双方独有成功数、代价胜数与差值分布。
    """
    left = {index for index, case in enumerate(cases) if case[base]["status"] == "ok"}
    right = {index for index, case in enumerate(cases) if case[test]["status"] == "ok"}
    common = sorted(left & right)
    result = dict(base=base, test=test, common=len(common), base_only=len(left - right),
                  test_only=len(right - left))
    for key in (*METRICS, "solve_ms", "pipeline_ms", "extra_m"):
        first = values([cases[index][base] for index in common], key)
        second = values([cases[index][test] for index in common], key)
        delta = (second - first) * 1000 if key == "extra_m" else (second / first - 1) * 100
        if key == "physical":
            result["wins"] = int(sum(delta < 0))
            result["ties"] = int(sum(delta == 0))
        label = "extra_mm" if key == "extra_m" else key + "_pct"
        for level in (10, 50, 90):
            result[f"{label}_p{level}"] = np.percentile(delta, level)
    # 同一曲线整体拉伸时 T^7 E 不变，分离仅靠降速带来的 snap 改善。
    shape = {}
    for mode in (base, test):
        rows = [cases[index][mode] for index in common]
        shape[mode] = values(rows, "snap") * values(rows, "duration_s") ** 7
    result["normalized_snap_pct_p50"] = np.median((shape[test] / shape[base] - 1) * 100)
    return result


def stratify(cases: list) -> list:
    """@brief 按初始段数的上四分位数分组，避免按求解后的质量挑样本。
    @param cases 已按折线去重的任务。
    @return 两类几何上相同消融的配对统计。
    """
    counts = values([case["native"] for case in cases], "cells")
    threshold = np.percentile(counts, 75)
    results = []
    for complex_route in (False, True):
        subset = [case for case, count in zip(cases, counts) if (count >= threshold) == complex_route]
        for base, test in (("hull", "native"), ("imported", "native"), ("native", "multi"),
                           ("native", "native_long"), ("native_fixed", "trust_fixed"),
                           ("trust_fixed", "multi_trust_fixed")):
            results.append(dict(threshold=threshold, at_least=complex_route, tasks=len(subset),
                                **pair(subset, base, test)))
    return results


def frames(root: Path) -> list:
    """@brief 汇聚逐轨逐帧重复，检查会话、整段与迁移证明。
    @param root 原始跨帧实验目录。
    @return 窗外帧仍在分母内的记录，拒绝丢帧及证明不一致。
    """
    histories = defaultdict(lambda: defaultdict(list))
    for lidar in (2, 3):
        for row in read(root / f"updates{lidar}.csv"):
            if row["reference_clear"] != row["migrated_clear"]:
                raise ValueError("migration mismatch")
            for method in ("cold", "update"):
                row[method + "_total_ms"] = float(row["capture_ms"]) + float(row[method + "_ms"])
            histories[lidar, int(row["anchor"]), row["ray"]][int(row["frame"])].append(row)

    result = []
    for (_, anchor, _), history in histories.items():
        end = {10: 34, 34: 61}[anchor]
        if set(history) != set(range(anchor + 1, end + 1)):
            raise ValueError("frame gap")
        result.extend(reduce_runs(group, 4) for group in history.values())
    print("histories", len(histories), "task frames", len(result))
    return result


def stream(rows: list, label: str) -> dict:
    """@brief 当前域内比较几何构造与旧轨复证的代价，限定同帧双方都能建场。
    @param rows 相同筛选规则的任务帧。
    @param label 筛选条件。
    @return 迁移与重证耗时、重用量以及扫掠与两场同时放行的计数。
    """
    result = dict(group=label, frames=len(rows))
    for key in ("cold_ready", "warm_ready", "map_clear", "cold_clear", "reference_clear",
                "migrated_clear", "pieces", "reused", "leaves", "retained", "invalidated",
                "added", "removed", "clipped", "blocked", "restarted"):
        result[key] = int(sum(values(rows, key)))
    cold = values(rows, "cold_clear").astype(bool)
    warm = values(rows, "migrated_clear").astype(bool)
    safe = values(rows, "map_clear").astype(bool)
    result.update(cold_only=int(sum(cold & ~warm & safe)), warm_only=int(sum(warm & ~cold & safe)),
                  both=int(sum(warm & cold & safe)), sweep_reject=int(sum((cold | warm) & ~safe)))
    # 回放策略估计，仅在原图仍通过且增量未证时补建冷场，复用风险采集。
    retry = safe & ~warm
    hybrid = values(rows, "update_total_ms") + retry * values(rows, "cold_ms")
    result["retry_count"] = int(sum(retry))
    result["hybrid_build_ms_p50"] = np.median(hybrid)
    result["hybrid_build_ms_p95"] = np.percentile(hybrid, 95)
    result["hybrid_build_ms_mean"] = np.mean(hybrid)
    result["cold_total_ms_mean"] = np.mean(values(rows, "cold_total_ms"))
    result.update(times(rows, ("capture_ms", "cold_ms", "update_ms", "cold_total_ms", "update_total_ms")))
    ready = [row for row in rows if row["warm_ready"] == "1"]
    result.update(times(ready, ("proof_ms", "reuse_ms")))
    return result


def plot(root: Path, results: list, pairs: list, ready: dict) -> None:
    """@brief 比较求解耗时、质量分布和共同可建场时的中位开销。
    @param root 输出路径。
    @param results 各组全任务结果。
    @param pairs 配对质量表。
    @param ready 两种场均可用的任务帧统计。
    """
    figure, axes = plt.subplots(1, 3, figsize=(13, 4), layout="constrained")
    latency, quality, replay = axes
    modes = ("native", "multi", "trust", "multi_trust", "native_fixed", "multi_trust_fixed",
             "native_long", "multi_trust_long")
    colors = ["#186b76", "#c7612c"]
    for index, mode in enumerate(modes):
        row = next(item for item in results if item["mode"] == mode)
        latency.barh(index, row["solve_ms_p50"], color=colors[index % 2])
        if mode == "native":
            continue
        change = next(item for item in pairs if item["base"] == "native" and item["test"] == mode)
        quality.plot([change["physical_pct_p10"], change["physical_pct_p90"]], [index, index],
                     color=colors[index % 2], lw=2)
        quality.scatter(change["physical_pct_p50"], index, color=colors[index % 2])
    latency.set_yticks(range(len(modes)), modes)
    latency.set_title("Solve time · median (ms)")
    quality.set_title("Cost vs native · P10 / P50 / P90 (%)")
    quality.axvline(0, color="gray", ls="--")
    quality.set_yticks([])
    for axis in (latency, quality):
        axis.set_ylim(len(modes) - 0.5, -0.5)

    # 两种建场开销均含采集，认证开销另列，避免混用分母。
    fields = ("cold_total", "update_total", "proof", "reuse")
    bars = replay.barh(("Cold", "Update", "Reprove", "Transfer"),
                       [ready[key + "_ms_p50"] for key in fields], color=colors * 2)
    replay.bar_label(bars, fmt="%.3f", padding=3)
    replay.margins(x=0.3)
    replay.invert_yaxis()
    replay.set_title("Frame replay · median (ms)")
    figure.savefig(root / "stage3.png", dpi=135)
    plt.close(figure)


def main() -> None:
    """@brief 读取两阶段目录，复核原始样本并生成配对、消融与跨帧汇总。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("output", type=Path)
    parser.add_argument("previous", type=Path)
    args = parser.parse_args()
    root = args.output
    cases = routes(root, args.previous, 2) + routes(root, args.previous, 3)
    if len(cases) != 125:
        raise ValueError("changed forest cohort")
    results = [summary(cases, mode) for mode in ARMS]
    pairs = [pair(cases, base, test) for base in ARMS for test in ARMS if base != test]
    save(root / "summary.csv", results)
    save(root / "paired.csv", pairs)
    save(root / "strata.csv", stratify(cases))

    # 保留所有在窗尝试的分母，双方可用的子集另外分析更新和证明成本。
    history = frames(root)
    window = [row for row in history if int(row["in_window"])]
    ready = [row for row in window if int(row["warm_ready"]) and int(row["cold_ready"])]
    cohorts = [stream(window, "window"), stream(ready, "ready"),
               stream([row for row in ready if int(row["invalidated"])], "invalidated"),
               stream([row for row in ready if not int(row["invalidated"])], "no_invalidation")]
    save(root / "stream.csv", cohorts)
    plot(root, results, pairs, cohorts[1])


if __name__ == "__main__":
    main()
