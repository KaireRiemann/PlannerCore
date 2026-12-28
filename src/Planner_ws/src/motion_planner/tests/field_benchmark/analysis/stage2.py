"""复核两阶段的一致性，输出同任务分项开销、工作量和配对质量变化。"""
import argparse
import csv
from collections import defaultdict
from pathlib import Path

import numpy as np

from compare import METRICS, ROUNDS, Route, load, values


PROOF = ("field", "late_only", "hierarchy", "reuse", "delay", "combined")
ARMS = ("hull", "hull_late", "hull_coupled", *PROOF, "coupled", "outer", "analytic",
        "neutral", "neutral_coupled", "neutral_analytic", "native", "native_coupled", "native_analytic")
TIMES = ("solve_ms", "verify_ms", "ciri_ms", "atlas_ms", "metric_ms")
SIGNATURE = ("status", "ray", "cells", "guide", "chord_m", "iterations", "evaluations", "stop",
             "best_step", *METRICS, "extra_m", "outside_m")
PAIRS = (("hull", "hull_late"), ("hull_late", "hull_coupled"), ("hull_coupled", "native_coupled"),
         ("neutral_coupled", "native_coupled"), ("hull_coupled", "coupled"), ("field", "combined"),
         ("delay", "combined"), ("combined", "coupled"),
         ("coupled", "outer"), ("outer", "analytic"), ("coupled", "analytic"),
         ("combined", "analytic"), ("neutral", "native"), ("neutral_analytic", "native_analytic"),
         ("native", "native_coupled"), ("native_coupled", "native_analytic"),
         ("hull", "native"), ("hull", "native_coupled"), ("hull", "native_analytic"))


def aggregate(rows: list[dict]) -> dict:
    """@brief 核对求解确定性及连续认证记录，以单任务为计时统计单位。
    @param rows 一个实验组同一任务的八次有效测量。
    @return 合并后的代表值，时延保留毫秒，数据不一致时中止。
    """
    if sorted(int(row["round"]) for row in rows) != list(range(1, ROUNDS + 1)):
        raise ValueError("incomplete rounds")
    first = rows[0].copy()
    for key in first:
        if key not in (*TIMES, "round") and any(row[key] != first[key] for row in rows):
            raise ValueError(f"nondeterministic {key} in {first}")
    if first["status"] == "ok":
        if not first["mode"].startswith("hull") and int(first["field_passes"]) == 0:
            raise ValueError("missing certificate")
        if not all(0 < float(first[key]) <= limit for key, limit in
                   {"peak_v": 6, "peak_a": 10, "peak_j": 60}.items()):
            raise ValueError("unexpected dynamics")

    # 先在同轮合并成本。共同的参考前端时间包含生成 CIRI，不参加两种几何的相加。
    for row in rows:
        row["geometry_ms"] = float(row["ciri_ms"]) + float(row["atlas_ms"])
        row["pipeline_ms"] = row["geometry_ms"] + float(row["solve_ms"])
    for key in (*TIMES, "geometry_ms", "pipeline_ms"):
        first[key] = np.median([float(row[key]) for row in rows])
    return first


def verify(case: dict, baseline: dict) -> None:
    """@brief 对照第一阶段与本轮逐步认证，拒绝不一致的终止状态或质量。
    @param case 当前任务各方法的结果。
    @param baseline 同一折线的首阶段结果。
    """
    if set(case) != set(ARMS):
        raise ValueError("incomplete arms")
    for mode in ("hull", "hull_late", *PROOF):
        original = baseline["hull" if mode.startswith("hull") else "field"]
        for key in SIGNATURE:
            if original[key] != case[mode][key]:
                raise ValueError(f"baseline mismatch in {mode} {key} at {original}")
    for mode, row in case.items():
        if row["ray"] != baseline["field"]["ray"] or row["cells"] != case["field"]["cells"]:
            raise ValueError("different case")
        if mode.startswith("native") and row["ciri_ms"] != 0:
            raise ValueError("unexpected native dependency")


def read_cases(folder: Path, reference: Path) -> list[dict]:
    """@brief 按录包、帧与引导编号关联两次实验。
    @param folder 本轮两个逐次 CSV 的目录。
    @param reference 第一阶段原始数据目录。
    @return 全部去重任务的配对列表。
    """
    original = {}
    for case in load(reference):
        row = case["field"]
        original[Route(row["lidar"], int(row["frame"]), int(row["guide"]))] = case
    trials = defaultdict(lambda: defaultdict(list))
    for lidar in (2, 3):
        with (folder / f"lidar{lidar}.csv").open() as source:
            for row in csv.DictReader(source):
                if None in row or None in row.values():
                    raise ValueError("malformed stage two data")
                route = Route(lidar, int(row["frame"]), int(row["guide"]))
                row["lidar"] = lidar
                trials[route][row["mode"]].append(row)
    if original.keys() != trials.keys():
        raise ValueError("different guides")
    result = []
    for route, group in trials.items():
        case = {mode: aggregate(rows) for mode, rows in group.items()}
        verify(case, original[route])
        result.append(case)
    return result


def summarize(cases: list[dict], folder: Path) -> None:
    """@brief 保存完整分布统计，保留未获解的尝试和各层证书计数。
    @param cases 已通过一致性检查的配对实验。
    @param folder 输出汇总 CSV 的目录。
    """
    counters = ("reject", "convex", "recursive", "reused", "leaves", "violations", "unresolved",
                "deferred", "replayed", "active", "updates", "metric_reject", "fallbacks")
    metrics = (*TIMES, "geometry_ms", "pipeline_ms", "iterations", "evaluations", "checks", "field_cells")
    output = []
    for mode in ARMS:
        passed = [case for case in cases if case[mode]["status"] == "ok"]
        row = {"mode": mode, "success": len(passed), "tasks": len(cases)}
        for key in metrics:
            for percentile in (50, 95):
                row[f"{key}_p{percentile}"] = round(np.percentile(values(cases, mode, key), percentile), 6)
        for key in counters:
            row[key] = int(sum(values(cases, mode, key)))
        output.append(row)
    with (folder / "summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=output[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(output)


def paired(cases: list[dict], folder: Path) -> None:
    """@brief 共同成功任务上的配对变化，另存各侧独有的成功数。
    @param cases 已核验的全部任务。
    @param folder 输出目录，余量变化用毫米，其余为百分比。
    """
    output = []
    for base, test in PAIRS:
        pairs = [case for case in cases if case[base]["status"] == case[test]["status"] == "ok"]
        if not pairs:
            raise ValueError("empty intersection")
        for key in (*METRICS, "extra_m", "geometry_ms", "solve_ms", "pipeline_ms"):
            old = values(pairs, base, key)
            new = values(pairs, test, key)
            change = (new - old) * 1000 if key == "extra_m" else 100 * (new / old - 1)
            row = {"base": base, "test": test, "metric": key, "n": len(pairs),
                   "base_only": sum(case[base]["status"] == "ok" for case in cases) - len(pairs),
                   "test_only": sum(case[test]["status"] == "ok" for case in cases) - len(pairs),
                   "lower": int(sum(new < old))}
            for percentile in (10, 50, 90):
                row[f"p{percentile}"] = round(np.percentile(change, percentile), 6)
            output.append(row)
    with (folder / "paired.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=output[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("reference", type=Path)
    args = parser.parse_args()
    data = read_cases(args.folder, args.reference)
    summarize(data, args.folder)
    paired(data, args.folder)
    print("Matched reference outcomes and six proof ablations on", len(data), "routes")
