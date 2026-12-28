"""绘制逐任务代价差异与延迟分布。"""
import argparse
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
from matplotlib import pyplot as plt
from compare import EXCURSION_M, MODES, load, values


def plot(folder: Path) -> None:
    """@brief 以实际跨域距离分层，展示收益异质性和单任务耗时尾部。
    @param folder 包含原始 CSV 的目录，输出同目录 comparison.png。
    """
    cases = load(folder)
    pairs = [case for case in cases if case["hull"]["status"] == case["field"]["status"] == "ok"]
    if not pairs:
        raise ValueError("no paired solutions")
    cost = values(pairs, "field", "physical") / values(pairs, "hull", "physical")
    delta_pct = 100 * (cost - 1)
    outside_m = values(pairs, "field", "outside_m")
    order = np.argsort(delta_pct)

    # 逐任务排序，不把重复计时当作额外路线。
    figure, (left, right) = plt.subplots(1, 2, figsize=(12, 4.6), layout="constrained")
    teal = "#087e80"
    blue = "#395789"
    orange = "#c36931"
    for crossed, color, label in [(True, teal, "Left assigned cell"), (False, blue, "No exit observed")]:
        mask = (outside_m[order] > EXCURSION_M) == crossed
        left.scatter(np.flatnonzero(mask) + 1, delta_pct[order][mask], color=color, s=18,
                     label=f"{label}  ({sum(mask)})")
    left.axhline(0, color="#687783", linewidth=0.9)
    left.set(title="Full field vs. bound hull", xlabel="Paired routes ranked by cost change",
             ylabel="Change in time + snap cost (%)")
    left.legend(loc="upper left", frameon=False)

    # 计时包含未获解的尝试，场组包含独立建场，绑定组没有建场开销。
    for mode, color in zip(MODES, (blue, "#85838e", teal, orange)):
        attempts = [case for case in cases if case[mode]["status"] != "no_field"]
        if not attempts:
            continue
        times_ms = np.sort(values(attempts, mode, "total_ms"))
        fraction = np.arange(1, len(attempts) + 1) / len(attempts)
        right.step(times_ms, fraction, where="post", label=mode, color=color, linewidth=2)
    right.set(xscale="log", title="Backend latency including field build",
              xlabel="Median of eight repetitions (ms, log scale)", ylabel="Fraction completed")
    right.legend(loc="lower right", frameon=False)
    for axis in (left, right):
        axis.spines[["top", "right"]].set_visible(False)
        axis.grid(axis="y", alpha=0.18)
    figure.savefig(folder / "comparison.png", dpi=155)
    plt.close(figure)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("results", type=Path)
    args = parser.parse_args()
    plot(args.results)
