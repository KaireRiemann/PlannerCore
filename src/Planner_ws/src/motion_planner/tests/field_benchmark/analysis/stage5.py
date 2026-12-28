"""第五阶段，按森林、锚帧与任务配对，验证失败分母和共同接管时钟。"""
import argparse
from collections import defaultdict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

from stage3 import match, read, reduce_runs, save, times, values

REPEATS = 3
HORIZON = 10
RESERVE_M = 0.020
COST_BAND = 1.03
STATIC = ("nominal", "post", "padded", "balanced", "turn", "combined")
STARTS = ("carry", "cold", "points", "warm")
QUALITY = ("duration_s", "length_m", "snap", "physical", "peak_v", "peak_a", "peak_j", "clearance_m")
ERRORS = ("err_p", "err_v", "err_a", "err_j")


def groups(root: Path, suite: str) -> dict:
    """@brief 先逐轮计算路径时间再取中位数。共享图时间不重复计入单任务。
    @param root 实验 CSV 目录。
    @param suite 实验前缀。
    @return 以森林、锚点、任务和帧索引的分组。轮次或非计时字段漂移时报错。
    """
    bins = defaultdict(lambda: defaultdict(list))
    for lidar in (2, 3):
        for row in read(root / f"{suite}{lidar}.csv"):
            frame = int(row["frame"])
            anchor = int(row.get("anchor", frame))
            key = (lidar, anchor, row.get("task"), frame)
            mode = row.get("mode", "graph")
            if "capture_ms" in row:
                for side in ("cold", "update"):
                    row[f"{side}_total_ms"] = float(row["capture_ms"]) + float(row[f"{side}_ms"])
            bins[key][mode].append(row)
    return {key: {mode: reduce_runs(rows, REPEATS) for mode, rows in group.items()}
            for key, group in bins.items()}


def ok(row: dict) -> bool:
    """@brief 核对获证状态及指标。
    @param row 单个候选。
    @return 成功有证为真，失败无质量列为假，状态矛盾抛异常。
    """
    if row["status"] == "unverified" and all(not row[key] for key in QUALITY):
        return False
    if row["status"] != "ok" or not all(np.isfinite(float(row[key])) for key in QUALITY):
        raise ValueError(row)
    objective = 10 * float(row["duration_s"]) + 1e-5 * float(row["snap"])
    if not np.isclose(objective, float(row["physical"]), rtol=1e-9):
        raise ValueError(row)
    if row["mode"] != "nominal" and float(row["clearance_m"]) < RESERVE_M:
        raise ValueError(row)
    return True


def check_static(root: Path, previous: Path) -> dict:
    """@brief 对齐第四阶段全部全局请求，复核门限和代价带。
    @param root 新实验目录。
    @param previous 第四阶段目录。
    @return 完整且未遗漏失败的配对表。
    """
    cases = groups(root, "choices")
    old = {(lidar, int(row["frame"]), row["task"], int(row["frame"])): row for lidar in (2, 3)
           for row in read(previous / f"global{lidar}.csv") if row["round"] == "1" and row["mode"] == "joint"}
    if cases.keys() != old.keys():
        raise ValueError("different stage four requests")
    for key, group in cases.items():
        if set(group) != set(STATIC) or any(int(row["evaluations"]) != 600 for row in group.values()):
            raise ValueError(key)
        match(group["nominal"], old[key], ("chord_m", "status", "evaluations", "seed",
                                           "best_step", *QUALITY[:-1], "extra_m"))
        for first, second in (("nominal", "post"), ("padded", "balanced"), ("turn", "combined")):
            base, test = group[first], group[second]
            match(base, test, ("connected", "generated", "candidates", "evaluations", "changed"))
            if first == "nominal":
                if base["meets"] == "1":
                    match(base, test, QUALITY)
                continue
            if ok(base) != ok(test) or (ok(test) and float(test["physical"]) > COST_BAND * float(base["physical"])):
                raise ValueError(key)
    return cases


def check_chain(root: Path, suite: str, static: dict) -> dict:
    """@brief 验证全部帧的反馈连续性、求值上限和 PVAJ 误差。
    @param root 实验目录。
    @param suite 固定种子、修复或冻结实验。
    @param static 与第四阶段对齐的全部请求。
    @return 含停止后空记录的逐帧对照表，缺帧或接管异常抛错。
    """
    cases = groups(root, suite)
    anchors = [key for key in static if key[1] in (10, 34)]
    modes = (*STARTS, "rebuild") if suite == "rolling" else STARTS
    if len(cases) != len(anchors) * HORIZON:
        raise ValueError("incorrect horizon")
    for lidar, anchor, task, _ in anchors:
        live = None
        for frame in range(anchor + 1, anchor + HORIZON + 1):
            group = cases[lidar, anchor, task, frame]
            row = group["warm"]
            if live is None:
                live = int(row["started"])
                if live != ok(static[lidar, anchor, task, anchor]["padded"]):
                    raise ValueError("different anchor set")
            if set(group) != set(modes) or int(row["live"]) != live or float(row["dt_s"]) != 0.1:
                raise ValueError(row)
            if live and not all(float(row[key]) > 0 for key in ("v0", "a0", "j0")):
                raise ValueError(row)
            # 所有组拥有同一接管状态。只允许当前帧通过复核的指定候选驱动后续帧。
            leader = next((mode for mode in ("warm", "cold", "rebuild") if mode in group and ok(group[mode])), None)
            for mode, result in group.items():
                match(row, result, ("started", "live", "v0", "a0", "j0", "merged", "retimed", "warm_ready"))
                if int(result["chosen"]) != int(mode == leader):
                    raise ValueError(result)
                budget = 1 if mode == "carry" else 100
                if int(result["evaluations"]) > budget or (not live and int(result["evaluations"])):
                    raise ValueError(result)
                if ok(result) and not all(0 <= float(result[key]) <= 1e-5 for key in ERRORS):
                    raise ValueError(result)
            live = int(leader is not None)
    return cases


def summary(suite: str, rows: list) -> dict:
    """@brief 统计成功率和耗时，质量限成功解，求解时间限实际调用。
    @param suite 实验组。
    @param rows 静态任务或进入接管的帧，保留缺场失败。
    @return 单方法的成功数、工作量及质量分位数。
    """
    winners = [row for row in rows if ok(row)]
    runs = [row for row in rows if int(row["evaluations"])]
    result = dict(suite=suite, mode=rows[0]["mode"], requests=len(rows), invoked=len(runs), success=len(winners),
                  meets=sum(float(row["clearance_m"]) >= RESERVE_M for row in winners))
    result.update(times(rows if suite == "choices" else runs, ("elapsed_ms", "evaluations")))
    result.update(times(winners, QUALITY))
    result["clearance_min_m"] = min(values(winners, "clearance_m"))
    return result


def paired(suite: str, cases: list, base: str, test: str) -> dict:
    """@brief 对双成功任务先算相对变化后取分位，两侧单独成功另报。
    @param suite 实验名。
    @param cases 同一任务或接管帧的多组结果。
    @param base 基准名。
    @param test 被测方法。
    @return 有方向的配对统计，余量使用绝对毫米差。
    """
    common = [case for case in cases if ok(case[base]) and ok(case[test])]
    result = dict(suite=suite, base=base, test=test, common=len(common),
                  lost=sum(ok(case[base]) for case in cases) - len(common),
                  gained=sum(ok(case[test]) for case in cases) - len(common))
    for key in ("physical", "snap", "duration_s", "length_m", "clearance_m"):
        before = values([case[base] for case in common], key)
        after = values([case[test] for case in common], key)
        delta = 1000 * (after - before) if key == "clearance_m" else 100 * (after / before - 1)
        label = "mm" if key == "clearance_m" else key + "_pct"
        result[label + "_up"] = np.count_nonzero(delta > 0)
        result[label + "_down"] = np.count_nonzero(delta < 0)
        for level in (10, 50, 90):
            result[f"{label}_p{level}"] = np.percentile(delta, level)
        result[label + "_mean"] = np.mean(delta)
    return result


def maintenance(root: Path, fixed: dict) -> list:
    """@brief 分开统计图更新和联合场维护，含失败与双发布子集。
    @param root 数据目录。
    @param fixed 固定种子逐帧记录。
    @return 冷建和增量路径的配对时间表。
    """
    edges = groups(root, "edges")
    if set(edges) != {(lidar, frame, None, frame) for lidar in (2, 3) for frame in range(10, 62)}:
        raise ValueError("incomplete graphs")
    graph = [case["graph"] for key, case in edges.items() if key[-1] > 10]
    rows = [case["warm"] for case in fixed.values()]
    ready = [row for row in rows if row["warm_ready"] == row["cold_ready"] == "1"]
    steady = [row for row in ready if row["restarted"] == "0"]
    result = []
    for label, subset in (("graph", graph), ("field", rows), ("published", ready), ("retained", steady)):
        suffix = "_ms" if label == "graph" else "_total_ms"
        cold = values(subset, "cold" + suffix)
        update = values(subset, "update" + suffix)
        record = dict(scope=label, count=len(subset), faster=sum(update < cold),
                      cold_mean_ms=np.mean(cold), update_mean_ms=np.mean(update))
        for name, samples in (("cold", cold), ("update", update)):
            for level in (50, 95):
                record[f"{name}_p{level}_ms"] = np.percentile(samples, level)
        result.append(record)
    return result


def trajectories(suite: str, data: dict) -> list:
    """@brief 保留每个机会的风险集、接管数与当帧失效归因。
    @param suite 回放方案。
    @param data 含停止后占位的完整数据。
    @return 按距锚帧的步数统计的链留存表。
    """
    result = []
    for step in range(1, HORIZON + 1):
        groups_at_step = [case for key, case in data.items() if key[-1] - key[1] == step]
        rows = [case["warm"] for case in groups_at_step if int(case["warm"]["live"])]
        ready = sum(int(row.get("ready", row["warm_ready"])) for row in rows)
        count = sum(int(row["chosen"]) for case in groups_at_step for row in case.values())
        result.append(dict(suite=suite, step=step, live=len(rows), ready=ready, continued=count,
                           repairs=sum(int(row.get("attempted", 0)) for row in rows),
                           restored=sum(int(row.get("attempted", 0)) * int(row.get("ready", 0)) for row in rows)))
    return result


def feedback_latency(root: Path) -> list:
    """@brief 按轮汇总修复组热启动优先、失败回退冷启动的串行时间。
    @param root 回放数据目录。
    @return 每个实际接管帧的决策和耗时中位数，含共享图及不含共享图分别计算。
    """
    trials = defaultdict(dict)
    for lidar in (2, 3):
        for row in read(root / f"repair{lidar}.csv"):
            if row["mode"] in ("warm", "cold") and int(row["live"]):
                key = (lidar, row["anchor"], row["frame"], row["task"], row["round"])
                trials[key][row["mode"]] = row

    # 含真实缺场和失败开销。剔除仅为对照而运行的支路及独立场重建。
    records = defaultdict(list)
    for key, pair in trials.items():
        lidar, anchor, frame, task, repeat = key
        warm, cold = pair["warm"], pair["cold"]
        decision = next((row["mode"] for row in (warm, cold) if ok(row)), "stop")
        local_ms = sum(float(warm[field]) for field in
                       ("capture_ms", "update_ms", "cut_ms", "repair_ms", "elapsed_ms"))
        if decision != "warm":
            local_ms += float(cold["elapsed_ms"])
        # 仅作同状态离线诊断。重搜后先试冷启动；场连续时先试热启动。
        first = cold if int(warm["attempted"]) else warm
        alternate = warm if int(warm["attempted"]) else cold
        reordered_ms = local_ms
        if decision == "warm":
            reordered_ms += float(cold["elapsed_ms"])
        if ok(first):
            reordered_ms -= float(alternate["elapsed_ms"])
        records[key[:-1]].append(dict(lidar=lidar, anchor=anchor, frame=frame, task=task,
                                      round=repeat, decision=decision, attempted=warm["attempted"],
                                      local_ms=local_ms, serial_ms=local_ms + float(warm["graph_ms"]),
                                      first=first["mode"], first_ok=int(ok(first)), reordered_ms=reordered_ms))
    return [reduce_runs(rows, REPEATS) for rows in records.values()]


def plot(root: Path, summaries: list, history: list, comparisons: list) -> None:
    """@brief 绘制门限、逐帧留存和热启动对照，成功率分母分别标明。
    @param root 输出目录。
    @param summaries 逐组汇总。
    @param history 逐步留存。
    @param comparisons 配对比较。
    """
    figure, axes = plt.subplots(1, 3, figsize=(13, 4.2), layout="constrained")
    gate, trace, warm = axes
    blue, gold, green = "#286296", "#c67224", "#158375"
    static = [row for row in summaries if row["suite"] == "choices"]
    bars = gate.barh([row["mode"] for row in static], [row["meets"] for row in static], color=green)
    gate.bar_label(bars, padding=4)
    len_static = static[0]["requests"]
    gate.set(xlim=(0, len_static), xlabel=f"Certified at +20 mm  /  {len_static}",
             title="Same global endpoints")
    gate.invert_yaxis()

    # 第零步只计实际启动的任务，后续每步只计选中接管的任务。
    for suite, color in (("frozen", blue), ("repair", green), ("rolling", gold)):
        rows = [row for row in history if row["suite"] == suite]
        trace.plot([rows[0]["live"]] + [row["continued"] for row in rows], marker="o", color=color, label=suite)
    trace.set(title="Chains still certified", xlabel="Handoff step (100 ms)", ylim=(-1, None))
    trace.legend(frameon=False)

    for suite, color in (("frozen", blue), ("repair", green)):
        rows = [row for row in summaries if row["suite"] == suite and row["mode"] in STARTS]
        warm.plot([row["mode"] for row in rows], [100 * row["success"] / row["requests"] for row in rows],
                  marker="o", color=color, label=f"{suite}, n={rows[0]['requests']}")
    warm.set(title="Paired starts", ylabel="Certified / live frames (%)", ylim=(0, 105))
    warm.legend(frameon=False, loc="lower right")
    delta = next(row for row in comparisons if row["suite"] == "frozen" and row["base"] == "carry")
    figure.suptitle(f"Forest NUBS    |    Frozen warm vs carry, median cost change {delta['physical_pct_p50']:+.2f}%",
                    fontweight="bold")
    for axis in axes:
        axis.spines[["right", "top"]].set_visible(False)
    figure.savefig(root / "stage5.png", dpi=160)
    plt.close(figure)


def analyze(root: Path, previous: Path) -> None:
    """@brief 核验五组数据并写出摘要。
    @param root 本轮实验目录。
    @param previous 第四阶段原始记录目录。
    """
    static = check_static(root, previous)
    cases = list(static.values())
    summaries = [summary("choices", [case[mode] for case in cases]) for mode in STATIC]
    comparisons = [paired("choices", cases, base, test) for base, test in (
        ("nominal", "post"), ("post", "padded"), ("nominal", "padded"), ("padded", "balanced"),
        ("padded", "turn"), ("turn", "combined"), ("padded", "combined"))]

    # 冻结、更新和修复必须从同一已证锚点集合出发。不同反馈历史只按步比较留存。
    history = []
    fixed = check_chain(root, "rolling", static)
    for suite in ("rolling", "repair", "frozen"):
        data = fixed if suite == "rolling" else check_chain(root, suite, static)
        for key, case in data.items():
            match(fixed[key]["warm"], case["warm"], ("started",))
            if key[-1] == key[1] + 1:
                match(fixed[key]["warm"], case["warm"], ("v0", "a0", "j0"))
        history.extend(trajectories(suite, data))
        live = [case for case in data.values() if case["warm"]["live"] == "1"]
        for mode in live[0]:
            summaries.append(summary(suite, [case[mode] for case in live]))
            if mode != "warm":
                comparisons.append(paired(suite, live, mode, "warm"))
    save(root / "feedback.csv", feedback_latency(root))
    save(root / "summary.csv", summaries)
    save(root / "paired.csv", comparisons)
    save(root / "chains.csv", history)
    save(root / "maintenance.csv", maintenance(root, fixed))
    plot(root, summaries, history, comparisons)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("previous", type=Path)
    arguments = parser.parse_args()
    analyze(arguments.root, arguments.previous)
