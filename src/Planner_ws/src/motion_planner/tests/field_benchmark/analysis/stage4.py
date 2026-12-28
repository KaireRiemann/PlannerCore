"""森林第四阶段，逐任务复核几何、计时、原始控制组和已证候选的单调性。"""
import argparse
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import linprog

from compare import METRICS
from stage3 import read, reduce_runs, save, times, values

GLOBAL = ("single", "separate", "one", "joint", "channels", "long", "reserve",
          "fixed", "split", "adaptive", "guarded")
LOCAL = ("hull", "imported", "shifted", "native", "fixed", "adaptive", "guarded")
REPEATS = 4
TOLERANCE_M = 1e-6
SHORT_BUDGET = 600
POLISH_BUDGET = 120


@dataclass(frozen=True)
class Key:
    """同一冻结地图上的任务键，局部和全局各自独立编号。"""
    lidar: int
    frame: int
    task: int

    def is_valid(self) -> bool:
        """@brief 检查任务来自本批六个快照。
        @return 录包和帧已知且方向或任务号非负时为真。
        """
        return self.lidar in (2, 3) and self.frame in (10, 34, 61) and self.task >= 0


def key_of(lidar: int, row: dict) -> Key:
    """@brief 为各类原始表提取唯一键。
    @param lidar 录包编号。
    @param row 原始字符串行。
    @return 冻结任务，非法帧中止。
    """
    key = Key(lidar, int(row["frame"]), int(row["task"]))
    if not key.is_valid():
        raise ValueError(key)
    return key


def audit(case: dict, global_map: bool) -> None:
    """@brief 逐组检查共同端点、求值预算和保留已证候选的约束。
    @param case 同一任务的完整消融记录。
    @param global_map 是否为全局大窗。
    """
    expected = GLOBAL if global_map else LOCAL
    if set(case) != set(expected):
        raise ValueError("missing arm")
    base = case["joint" if global_map else "native"]
    for name, row in case.items():
        if row["status"] not in ("ok", "unverified"):
            raise ValueError(row)
        budget = SHORT_BUDGET
        if name in ("reserve", "long", "fixed", "adaptive", "guarded"):
            budget += 2 * POLISH_BUDGET
        if name == "split":
            budget += POLISH_BUDGET
        if int(row["evaluations"]) > budget:
            raise ValueError("budget exceeded")

        # 长距任务必须交付完整端点，且路径长度不能小于弦长。
        if global_map:
            coordinates = [f"{end}_{axis}" for end in ("start", "goal") for axis in "xyz"]
            if any(row[key] != base[key] for key in coordinates + ["chord_m"]):
                raise ValueError("different endpoints")
            chord = float(row["chord_m"])
            if chord <= 15 or (row["status"] == "ok" and float(row["length_m"]) + TOLERANCE_M < chord):
                raise ValueError("local relay")
        if row["status"] == "ok":
            if min(float(row[key]) for key in METRICS) <= 0 or float(row["extra_m"]) < 0:
                raise ValueError("invalid quality")
            score = 10 * float(row["duration_s"]) + 1e-5 * float(row["snap"])
            if not np.isclose(float(row["physical"]), score, rtol=1e-9):
                raise ValueError("physical score drift")

        # 继续精修只允许替换为已证的更低物理代价，保护组另有原图半边长下界。
        if name not in ("fixed", "split", "adaptive", "guarded", "reserve") or not base["physical"]:
            continue
        if not row["physical"] or float(row["physical"]) > float(base["physical"]):
            raise ValueError("incumbent regression")
        if name == "guarded" and float(row["extra_m"]) < float(base["extra_m"]):
            raise ValueError("clearance regression")


def load_cases(root: Path, previous: Path, scope: str) -> dict:
    """@brief 读取四轮记录，局部对照逐字段匹配第三阶段。
    @param root 本轮目录。
    @param previous 第三阶段目录。
    @param scope 局部或全局文件前缀。
    @return 每个冻结任务所有方法的中位时间与确定性质量，缺组或漂移时报错。
    """
    raw = defaultdict(lambda: defaultdict(list))
    old = {}
    for lidar in (2, 3):
        for row in read(root / f"{scope}{lidar}.csv"):
            raw[key_of(lidar, row)][row["mode"]].append(row)
        if scope == "local":
            for row in read(previous / f"lidar{lidar}.csv"):
                if row["round"] == "1":
                    key = Key(lidar, int(row["frame"]), int(row["ray"]))
                    old[key, row["mode"]] = row

    result = {}
    for key, group in raw.items():
        case = {name: reduce_runs(rows, REPEATS) for name, rows in group.items()}
        audit(case, scope == "global")
        if scope == "local":
            for name in ("hull", "native", "imported"):
                for column in ("status", "best_step", "evaluations", *METRICS, "extra_m"):
                    if case[name][column] != old[key, name][column]:
                        raise ValueError(f"stage three mismatch {key} {name} {column}")
        result[key] = case
    if len(result) != {"local": 125, "global": 65}[scope]:
        raise ValueError("different cohort")
    return result


def overlap(root: Path, cases: dict) -> list:
    """@brief 对相邻凸域联立单位法向约束，求每个交叠的最大欧氏内切球。
    @param root 逐面原始输出目录。
    @param cases 唯一局部任务。
    @return 每任务最小交叠半径和初值、已证最优内点越界量，单位米。
    """
    faces = defaultdict(lambda: defaultdict(list))
    for lidar in (2, 3):
        for row in read(root / f"planes{lidar}.csv"):
            faces[key_of(lidar, row)][int(row["knot"])].append(row)
    results = []
    for key, case in cases.items():
        radii = []
        initial = []
        shifted = []
        for planes in faces[key].values():
            normals = np.column_stack([values(planes, axis) for axis in ("nx", "ny", "nz")])
            sizes = np.linalg.norm(normals, axis=1)
            if not np.allclose(sizes, 1, rtol=1e-10):
                raise ValueError("unnormalized face")
            # 世界坐标允许负值，半径非负，最小化负半径。
            dimension = normals.shape[1]
            objective = np.r_[np.zeros(dimension), -1]
            bounds = [(None, None)] * dimension + [(0, None)]
            solution = linprog(objective, A_ub=np.column_stack((normals, sizes)),
                               b_ub=-values(planes, "offset_m"), bounds=bounds, method="highs")
            if not solution.success:
                raise ValueError(f"empty overlap {key}")
            radii.append(-solution.fun)
            initial.append(max(values(planes, "initial_m")))
            shifted.append(max(values(planes, "shifted_m")))
        if not radii or max(initial) > TOLERANCE_M:
            raise ValueError("initial guide outside CIRI")
        item = dict(lidar=key.lidar, frame=key.frame, task=key.task, knots=len(radii),
                    min_radius_m=min(radii), min_initial_slack_m=-max(initial),
                    shifted_start_excess_m=max(shifted))
        for mode in ("hull", "imported", "native", "shifted"):
            row = case[mode]
            if row["pieces"] and int(row["pieces"]) != len(radii) + 1:
                raise ValueError("wrong knot count")
            item[mode + "_knot_m"] = row["knot_excess_m"]
            item[mode + "_physical"] = row["physical"]
        results.append(item)
    return results


def summary(scope: str, cases: list, mode: str) -> dict:
    """@brief 全尝试统计耗时，质量分位数仅取获证任务。
    @param scope 任务分组。
    @param cases 该分组记录。
    @param mode 方法。
    @return 成功数、耗时、调度、质量、安全余量诊断。
    """
    rows = [case[mode] for case in cases]
    success = [row for row in rows if row["status"] == "ok"]
    result = dict(scope=scope, mode=mode, tasks=len(rows), success=len(success))
    result.update(times(rows, ("elapsed_ms", "evaluations")))
    for key in ("search_ms", "geometry_ms", "channels_ms", "optimize_ms", "cells"):
        result[key + "_p50"] = np.median(values(rows, key)) if key in rows[0] else ""
    for key in (*METRICS, "extra_m", "pieces"):
        result[key + "_p50"] = np.median(values(success, key))
    result["extra_m_p10"] = np.percentile(values(success, "extra_m"), 10)
    for key in ("p10", "p50"):
        result["extra_mm_" + key] = result.pop("extra_m_" + key) * 1000
    # 附加包络的诊断阈值（毫米），独立记录软余量对应的 35 mm。
    for threshold_mm in (10, 20, 35):
        result[f"clear_{threshold_mm}mm"] = int(sum(values(success, "extra_m") * 1000 >= threshold_mm))
    result["alternate"] = sum(int(row.get("seed", 0)) > 0 for row in success)
    result["margin_rejects"] = int(sum(values(rows, "margin_rejects")))
    return result


def paired(scope: str, cases: list, base: str, test: str) -> dict:
    """@brief 共同成功逐任务比较，百分比以首组为分母，余量用毫米差。
    @param scope 任务组。
    @param cases 原始任务。
    @param base 分母组。
    @param test 对照组。
    @return 成败差异、代价胜负和差值分位数。
    """
    left = {index for index, case in enumerate(cases) if case[base]["status"] == "ok"}
    right = {index for index, case in enumerate(cases) if case[test]["status"] == "ok"}
    common = sorted(left & right)
    first = [cases[index][base] for index in common]
    second = [cases[index][test] for index in common]
    result = dict(scope=scope, base=base, test=test, common=len(common),
                  base_only=len(left - right), test_only=len(right - left))
    for key in (*METRICS, "elapsed_ms", "extra_m", "pieces"):
        old = values(first, key)
        new = values(second, key)
        if key == "extra_m":
            delta = (new - old) * 1000
            label = "extra_mm"
        else:
            delta = (new / old - 1) * 100
            label = key + "_pct"
        for level in (10, 50, 90):
            result[f"{label}_p{level}"] = np.percentile(delta, level)
        if key in ("physical", "extra_m", "pieces"):
            result[key + "_lower"] = int(sum(delta < 0))
            result[key + "_equal"] = int(sum(delta == 0))

    # 归一化 snap 排除整条轨迹等比例减速。
    shape_before = values(first, "snap") * values(first, "duration_s") ** 7
    shape_after = values(second, "snap") * values(second, "duration_s") ** 7
    result["shape_pct_p50"] = np.median((shape_after / shape_before - 1) * 100)
    return result


def figure(root: Path, summaries: list, pairs: list, intersections: list) -> None:
    """@brief 展示实际成功分母、配对余量损失与交叠越界证据。
    @param root 输出路径。
    @param summaries 组内计时与成功率。
    @param pairs 共同成功的配对表。
    @param intersections 最大球和内点的米制记录。
    """
    canvas, axes = plt.subplots(1, 3, figsize=(14, 4.8), layout="constrained")
    timing, tradeoff, geometry = axes
    green = "#116761"
    orange = "#b34d21"
    rows = [row for row in summaries if row["scope"] == "global"]
    bars = timing.barh([row["mode"] for row in rows], [row["elapsed_ms_p50"] for row in rows],
                       color=[green if row["success"] >= 60 else orange for row in rows])
    timing.bar_label(bars, labels=[f'{row["success"]}/65' for row in rows], padding=4)
    timing.invert_yaxis()
    timing.margins(x=0.3)
    timing.set_title("Median query (ms) · certified count")
    selected = [row for row in pairs if row["scope"] == "global" and row["base"] == "joint"
                and row["test"] in ("fixed", "split", "adaptive", "guarded", "long", "reserve")]
    # 余量的中位变化常为零，同时列出损失余量的轨迹数。
    changes = [0.0 - row["physical_pct_p50"] for row in selected]
    bars = tradeoff.barh([row["test"] for row in selected], changes, color=green)
    tradeoff.bar_label(bars, labels=[f'{value:.2f}%' for value in changes], padding=3)
    tradeoff.set_xlim(0, max(changes) * 1.55)
    for index, row in enumerate(selected):
        losses = row["extra_m_lower"]
        tradeoff.text(0.97, index, f'{losses}/{row["common"]}', va="center", ha="right",
                      transform=tradeoff.get_yaxis_transform(), color=orange)
    tradeoff.set_title("Median cost reduction vs joint")
    tradeoff.set_xlabel("Orange counts show clearance losses", color=orange)
    tradeoff.invert_yaxis()

    # 只用同一批 CIRI 几何，零值保留在图上。
    valid = [row for row in intersections if row["imported_knot_m"]]
    radii_mm = values(valid, "min_radius_m") * 1000
    excess_mm = values(valid, "imported_knot_m") * 1000
    geometry.scatter(radii_mm, excess_mm, c=np.where(excess_mm > TOLERANCE_M * 1000, orange, green),
                     alpha=0.68, s=22)
    geometry.set_xscale("log")
    geometry.set_yscale("symlog", linthresh=1)
    geometry.set_ylim(-0.25, max(excess_mm) * 1.5)
    geometry.set_xlabel("Smallest overlap inradius (mm)")
    geometry.set_ylabel("Largest knot violation (mm)")
    geometry.set_title("Unbound knots · same CIRI cells")
    canvas.savefig(root / "stage4.png", dpi=145)
    plt.close(canvas)


def check_diagnostics(root: Path, cases: dict) -> None:
    """@brief 重建联合场三路选优并比较附加初始配时诊断。
    @param root 逐支诊断记录。
    @param cases 长距主试验结果，不允许被诊断数据覆盖。
    """
    pools = defaultdict(lambda: defaultdict(list))
    for lidar in (2, 3):
        for row in read(root / f"diag{lidar}.csv"):
            pools[key_of(lidar, row)][row["speed_fraction"]].append(row)
    if set(pools) != set(cases):
        raise ValueError("different diagnostic cohort")

    # 按物理目标重建每种配时的最佳获证结果，原速必须逐任务匹配主试验。
    observations = []
    for key, rates in pools.items():
        primary = cases[key]["joint"]
        if set(rates) != {"1", "0.8"}:
            raise ValueError("missing timing control")
        result = dict(lidar=key.lidar, frame=key.frame, task=key.task)
        for speed, rows in rates.items():
            if sorted(int(row["seed"]) for row in rows) != [0, 1, 2]:
                raise ValueError("different guide pool")
            ok = [row for row in rows if row["status"] == "ok"]
            best = min(ok, key=lambda row: float(row["physical"]), default=None)
            label = "original" if speed == "1" else "slower"
            result[label + "_successes"] = len(ok)
            result[label + "_cost"] = best["physical"] if best else ""
            result[label + "_extra_m"] = best["extra_m"] if best else ""
        if result["original_cost"] != primary["physical"] or result["original_extra_m"] != primary["extra_m"]:
            raise ValueError("diagnostic diverged from joint")
        observations.append(result)
    save(root / "timing_control.csv", observations)


def main() -> None:
    """@brief 读取本轮及第三阶段数据，更新几何证明、分组、全配对和图。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    parser.add_argument("previous", type=Path)
    args = parser.parse_args()
    local = load_cases(args.root, args.previous, "local")
    global_cases = load_cases(args.root, args.previous, "global")
    check_diagnostics(args.root, global_cases)
    intersections = overlap(args.root, local)
    save(args.root / "overlap.csv", intersections)

    # 交叠半径分层阈值取一个体素宽减物理半边长；长距离另按原窗口全宽分层。
    narrow_m = 0.25 - 0.20
    groups = {"global": list(global_cases.values()),
              "over20": [case for case in global_cases.values() if float(case["joint"]["chord_m"]) > 20],
              "local": list(local.values()), "narrow": [], "wide": []}
    for item in intersections:
        label = "narrow" if item["min_radius_m"] <= narrow_m else "wide"
        groups[label].append(local[key_of(item["lidar"], item)])
    summaries = []
    pairs = []
    for scope, cases in groups.items():
        modes = GLOBAL if scope in ("global", "over20") else LOCAL
        summaries.extend(summary(scope, cases, mode) for mode in modes)
        pairs.extend(paired(scope, cases, base, test)
                     for base in modes for test in modes if base != test)
    save(args.root / "summary.csv", summaries)
    save(args.root / "paired.csv", pairs)
    figure(args.root, summaries, pairs, intersections)


if __name__ == "__main__":
    main()
