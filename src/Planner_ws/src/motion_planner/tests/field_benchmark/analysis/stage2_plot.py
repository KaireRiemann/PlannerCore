"""按同任务配对展示认证耗时、几何构造和二阶消融。"""
import argparse
from pathlib import Path

import matplotlib
import numpy as np

matplotlib.use("Agg")
from matplotlib import pyplot as plt
from stage2 import read_cases, values


def intervals(axis, cases: list[dict], modes: dict, key: str, title: str) -> None:
    """@brief 绘制每条路线八轮中位数的分布区间。
    @param axis 已创建的绘图坐标轴。
    @param cases 全部任务，不因求解失败剔除计时。
    @param modes 实验名至图例映射。
    @param key 毫秒制列名。
    @param title 子图标题。
    """
    for index, mode in enumerate(modes):
        low, middle, high = np.percentile(values(cases, mode, key), [10, 50, 95])
        axis.hlines(index, low, high, color="#98bdc8", linewidth=4)
        axis.scatter(middle, index, s=50, color="#124867", zorder=3)
        axis.annotate(f"{middle:.2f}", (middle, index), xytext=(0, 8),
                      textcoords="offset points", ha="center", fontsize=9)
    axis.set_yticks(range(len(modes)), modes.values())
    axis.set_ylim(len(modes) - 0.5, -0.75)
    axis.set(xscale="log", xlabel="Time (ms, log scale)", title=title)
    axis.grid(axis="x", alpha=0.15)


def plot(folder: Path, reference: Path) -> None:
    """@brief 绘制几何与曲率的配对代价分布，计时和轨迹质量分开统计。
    @param folder 本轮原始数据目录及输出图片位置。
    @param reference 第一阶段参考结果。
    """
    cases = read_cases(folder, reference)
    figure, (proof, cost, quality) = plt.subplots(1, 3, figsize=(14, 4.9), layout="constrained")
    intervals(proof, cases, {"field": "Reference", "hierarchy": "Hierarchy", "reuse": "+ Reuse",
                            "late_only": "Delay only", "combined": "Combined"},
              "verify_ms", "Verification · P10 / P50 / P95")
    intervals(cost, cases, {"hull": "Bound hull", "field": "Reference", "combined": "Combined",
                            "coupled": "Coupled", "analytic": "Analytic", "native_coupled": "Native coupled"},
              "pipeline_ms", "Geometry + solve · P10 / P50 / P95")

    # 对两种几何使用全窗缩放，在曲率对照中固定几何、缩放与认证策略。
    comparisons = [
        ("neutral_coupled", "native_coupled", "Native vs imported", "#087e80"),
        ("coupled", "analytic", "Analytic vs coupled", "#c56639"),
    ]
    for base, test, label, color in comparisons:
        pairs = [case for case in cases if case[base]["status"] == case[test]["status"] == "ok"]
        delta = values(pairs, test, "physical") / values(pairs, base, "physical") - 1
        quantile = (np.arange(len(pairs)) + 0.5) / len(pairs)
        quality.plot(100 * quantile, 100 * np.sort(delta), color=color, label=label, linewidth=2)
    quality.axhline(0, color="#677986", linewidth=0.8)
    quality.set(title="Paired physical cost", xlabel="Percentile across matched routes",
                ylabel="Change (%)  ·  lower is better")
    quality.grid(axis="y", alpha=0.15)
    quality.legend(frameon=False, loc="upper left", fontsize=9)
    for axis in (proof, cost, quality):
        axis.spines[["top", "right"]].set_visible(False)
    figure.savefig(folder / "ablation.png", dpi=150)
    plt.close(figure)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("folder", type=Path)
    parser.add_argument("reference", type=Path)
    args = parser.parse_args()
    plot(args.folder, args.reference)
