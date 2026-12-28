"""核验逐轮数据，按同一激光、帧和引导折线配对。"""
import argparse
import csv
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

import numpy as np


MODES = ("hull", "sample", "field", "compact")
METRICS = ("duration_s", "length_m", "snap", "physical", "peak_v", "peak_a", "peak_j")
ROUNDS = 8
RAYS = 24
EXCURSION_M = 1e-6


@dataclass(frozen=True)
class Route:
    """单个静态快照内的局部任务。"""
    lidar: int
    frame: int
    guide: int

    def isValid(self) -> bool:
        """@brief 检查脚本与原始录包的任务定义。
        @return 录包、帧及帧内引导编号匹配时为真。
        """
        return self.lidar in (2, 3) and self.frame in (10, 34, 61) and 0 <= self.guide < RAYS


def reduce_rounds(rows: list[dict]) -> dict:
    """@brief 验证重复试验一致性，计时按每种方法每个任务取中位数。
    @param rows 同一方向和实验组的所有重复记录。
    @return 含联合计时的代表行，缺轮或非确定性质量结果抛异常。
    """
    if sorted(int(row["round"]) for row in rows) != list(range(1, ROUNDS + 1)):
        raise ValueError("missing or duplicate trial")
    first = rows[0].copy()
    times = ("solve_ms", "verify_ms", "atlas_ms")
    for key in first:
        if key != "round" and key not in times and any(row[key] != first[key] for row in rows):
            raise ValueError(f"inconsistent {key} in {first}")
    if first["status"] == "no_field":
        return first

    # 联合耗时先逐次相加，避免把不同轮次的分位数当成同一次测量。
    for row in rows:
        row["total_ms"] = float(row["solve_ms"]) + float(row["atlas_ms"])
        row["other_ms"] = float(row["solve_ms"]) - float(row["verify_ms"])
    for key in (*times, "total_ms", "other_ms"):
        first[key] = np.median([float(row[key]) for row in rows])
    if first["status"] == "ok":
        limits = {"peak_v": 6, "peak_a": 10, "peak_j": 60}
        if not all(0 < float(first[key]) <= limit for key, limit in limits.items()):
            raise ValueError("inconsistent hard limits")
        if first["mode"] in ("field", "compact") and int(first["field_passes"]) == 0:
            raise ValueError("missing field proof")
        if first["mode"] in ("hull", "sample") and float(first["outside_m"]) > EXCURSION_M:
            raise ValueError("binding violation")
    return first


def load(folder: Path) -> list[dict]:
    """@brief 核验请求覆盖率，合并同帧完全相同引导线，保留最小射线编号。
    @param folder 含两份逐轮 CSV 的目录。
    @return 按任务配对的四组代表记录，数据不完整即报错。
    """
    unique = {}
    for lidar in (2, 3):
        groups = defaultdict(lambda: defaultdict(list))
        with (folder / f"lidar{lidar}.csv").open() as source:
            for row in csv.DictReader(source):
                if None in row or None in row.values():
                    raise ValueError("malformed row")
                groups[row["frame"], row["ray"]][row["mode"]].append(row)
        expected = {(str(frame), str(ray)) for frame in (10, 34, 61) for ray in range(RAYS)}
        if groups.keys() != expected:
            raise ValueError("incomplete requests")

        # 先记录所有请求的前端与后端成功数，再沿原始帧内顺序去重。
        counts = dict.fromkeys(MODES, 0)
        routed = 0
        for (frame, ray), trials in sorted(groups.items(), key=lambda item: int(item[0][1])):
            if set(trials) == {""} and trials[""][0]["status"] == "no_route":
                continue
            if set(trials) != set(MODES):
                raise ValueError(f"missing arm at {frame}/{ray}")
            routed += 1
            case = {mode: reduce_rounds(rows) for mode, rows in trials.items()}
            route = Route(lidar, int(frame), int(case["hull"]["guide"]))
            if not route.isValid() or any(int(row["guide"]) != route.guide for row in case.values()):
                raise ValueError("guide mismatch")
            for mode, row in case.items():
                counts[mode] += row["status"] == "ok"
                row["lidar"] = lidar
            unique.setdefault(route, case)
        print("requests", lidar, routed, counts)
    return list(unique.values())


def values(cases: list[dict], mode: str, metric: str) -> np.ndarray:
    """@brief 取出指定指标，保留配对顺序。
    @param cases 同一筛选条件下的任务列表。
    @param mode 实验组名。
    @param metric 带原始量纲的列名。
    @return 一维数值副本。
    """
    return np.array([float(case[mode][metric]) for case in cases])


def describe(cases: list[dict]) -> None:
    """@brief 在全部可用任务上统计成功率和耗时，含未获证的求解尝试。
    @param cases 已去重的配对任务。
    """
    for mode in MODES:
        runs = [case for case in cases if case[mode]["status"] != "no_field"]
        passed = [case for case in runs if case[mode]["status"] == "ok"]
        print(mode, len(passed), "/", len(cases), "attempts", len(runs))
        if not runs:
            continue
        for key in ("solve_ms", "atlas_ms", "total_ms", "verify_ms", "other_ms", "evaluations", "iterations"):
            print(key, np.round(np.percentile(values(runs, mode, key), [50, 95]), 4), end=" ")
        fraction = sum(values(runs, mode, "verify_ms")) / sum(values(runs, mode, "solve_ms"))
        print("verify fraction", round(fraction, 4))


def compare(cases: list[dict], base: str, test: str) -> None:
    """@brief 只在两组均通过同一地图复核时统计逐任务质量变化。
    @param cases 已去重的配对任务。
    @param base 参照组名称。
    @param test 实验组名称。
    """
    pairs = [case for case in cases if case[base]["status"] == case[test]["status"] == "ok"]
    print(test, "vs", base, len(pairs))
    if not pairs:
        return
    # 消除整体时间伸缩对七次时间尺度的影响，局部重分时仍会改变结果。
    duration_ratio = values(pairs, test, "duration_s") / values(pairs, base, "duration_s")
    snap_ratio = values(pairs, test, "snap") / values(pairs, base, "snap")
    print("unit duration snap (%)", np.median(snap_ratio * duration_ratio ** 7 - 1) * 100)
    for metric in (*METRICS, "extra_m", "solve_ms", "total_ms"):
        reference = values(pairs, base, metric)
        actual = values(pairs, test, metric)
        change = (actual - reference) * 1000 if metric == "extra_m" else (actual / reference - 1) * 100
        print(metric, np.round(np.percentile(change, [10, 50, 90]), 4), "lower", sum(actual < reference),
              "medians", round(np.median(reference), 5), round(np.median(actual), 5))


def stratify(cases: list[dict]) -> None:
    """@brief 按录包与事先可见的原走廊段数统计配对变化。
    @param cases 所有去重任务，只有两组都成功的结果参与统计。
    """
    pairs = [case for case in cases if case["hull"]["status"] == case["field"]["status"] == "ok"]
    if not pairs:
        return
    cells = values(pairs, "hull", "cells")
    lidar = values(pairs, "hull", "lidar")
    cost = values(pairs, "field", "physical") / values(pairs, "hull", "physical")
    outside_m = values(pairs, "field", "outside_m")
    crossed = outside_m > EXCURSION_M
    if crossed.any():
        print("excursion (m)", np.percentile(outside_m[crossed], [50, 90, 100]))
    split = np.median(cells)
    print("cell split", split)
    for mask in (lidar == 2, lidar == 3, cells <= split, cells > split, ~crossed):
        if mask.any():
            print("count, wins, exits, change (%)", mask.sum(), sum(cost[mask] < 1),
                  sum(crossed[mask]), 100 * np.median(cost[mask] - 1))
    for index in (np.argmin(cost), np.argmax(cost)):
        row = pairs[index]["hull"]
        print("extreme", row["lidar"], row["frame"], row["ray"], cost[index])


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("results", type=Path)
    args = parser.parse_args()
    data = load(args.results)
    describe(data)
    stratify(data)
    compare(data, "hull", "sample")
    compare(data, "hull", "field")
    compare(data, "sample", "field")
    compare(data, "field", "compact")
    escaping = [case for case in data if case["field"]["status"] == "ok"
                and float(case["field"]["outside_m"]) > EXCURSION_M]
    print("escaping", len(escaping))
    compare(escaping, "hull", "field")
