"""基于实测报告对比等输入的模型误差、观测匹配率和全链路覆盖率。"""
import argparse
import json

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap
from scene_view import AMBER, BLUE, GREEN, INK, MODES, MOTION, MUTED, RESULTS, SHAPE, configure

from perdictor.core.model import HORIZON, SENSOR_STEP_S
from perdictor.simulation.scene import LANES_M, MOTIONS, SHAPES

NAMES = ("准确中心", "开阔场", "森林")
PALETTE = (GREEN, BLUE, AMBER)
SPACING = .24


def horizons(error_axis, rate_axis, groups: list):
    """@brief 对齐时间轴绘制有匹配时的条件误差及全量误差门限通过率。
    @param[in,out] error_axis 以米计的误差曲线。
    @param[in,out] rate_axis 以百分数计的成功率曲线。
    @param groups 三路实测结果，顺序同 NAMES。
    """
    times = np.arange(1, HORIZON + 1) * SENSOR_STEP_S
    for name, color, series in zip(NAMES, PALETTE, groups):
        result = series["adaptive"]
        error_axis.plot(times, result["by_step_m"], ".-", lw=2.4, color=color, label=name)
        rate_axis.plot(times, 100 * np.array(result["within_rate"]), ".-", lw=2.4, color=color, label=name)
    error_axis.set_title("有当前匹配时    /    各步三维平均误差  (m)", loc="left")
    rate_axis.set_title("所有目标时刻    /    有匹配且误差 ≤ 0.5 m 的比例  (%)", loc="left")
    rate_axis.set_ylim(0, 105)
    error_axis.set_ylim(bottom=0)
    for axis in (error_axis, rate_axis):
        axis.set_xlabel("预测时长  (s)")
        axis.set_xticks(times)
    error_axis.legend(loc="upper left", fontsize=10)
    rate_axis.legend(loc="upper right", fontsize=10)


def comparison(axis, groups: list):
    """@brief 比较在同一观测输入和目标集合上的四种预测方案。
    @param[in,out] axis 指标热图绘图区。
    @param groups 真值、开阔和森林记录。
    """
    values = np.array([[series[mode]["ade_m"] for mode in MODES] for series in groups])
    axis.grid(False)
    palette = LinearSegmentedColormap.from_list("errors", ["#e0f4f2", "#14535b"])
    axis.imshow(values, aspect="auto", cmap=palette)
    axis.set_xticks(range(len(MODES)), list(MODES.values()))
    axis.set_yticks(range(len(NAMES)), NAMES)
    axis.set_title("四种模型    /    全时域 ADE  (m，越低越好)", loc="left")
    for (row, col), value in np.ndenumerate(values):
        color = "white" if value > values.mean() else INK
        axis.text(col, row, f"{value:.3f}", va="center", ha="center", color=color,
                  fontsize=13, weight="bold" if value == min(values[row]) else "normal")


def coverage(axis, groups: list):
    """@brief 仅以当前测量为分子，每个形状或距离通道均有等量机会。
    @param[in,out] axis 分组柱状图绘图区。
    @param groups 两个点云环境的结果。
    """
    labels = [SHAPE[key] for key in SHAPES] + [f"{depth} m" for depth in LANES_M]
    indices = np.arange(len(labels))
    for offset, name, color, series in zip((-.18, .18), NAMES[1:], PALETTE[1:], groups):
        report = series["adaptive"]
        samples = [report["shape"][key] for key in SHAPES] + list(report["lane"].values())
        ratios = [100 * sample["matched"] / sample["total"] for sample in samples]
        bars = axis.bar(indices + offset, ratios, width=.34, label=name, color=color)
        axis.bar_label(bars, fmt="%.0f", padding=3, fontsize=10)
    axis.axvline(len(SHAPES) - .5, color=MUTED, lw=.8, ls="--")
    axis.set_xticks(indices, labels)
    axis.set_ylim(0, 105)
    axis.set_title("观测匹配率    /    按形状和标称深度分别统计  (%)", loc="left")
    axis.legend(ncol=2, loc="upper right", fontsize=10)


def main():
    """@brief 从八次回放的汇总 JSON 生成统一配色的实测图。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("--font", required=True)
    configure(parser.parse_args().font)
    data = json.loads((RESULTS / "metrics.json").read_text())
    groups = [{mode: data[env][mode][branch] for mode in MODES}
              for env, branch in (("arena", "oracle"), ("arena", "mapping"), ("forest", "mapping"))]
    figure, axes = plt.subplots(2, 2, figsize=(15, 9))
    figure.subplots_adjust(left=.085, right=.965, top=.81, bottom=.105, wspace=.22, hspace=.49)
    figure.text(.065, .921, "随机运动障碍物   /   从准确中心到点云跟踪", size=23, weight="bold")
    figure.text(.065, .87, "每个环境 12 场 × 3 个目标 × 60 次预测    ·    上排为自适应模型    ·    全量比例把漏检也计入分母", color=MUTED, size=13)
    errors, rates, scores, matches = axes.flat
    horizons(errors, rates, groups)
    comparison(scores, groups)
    coverage(matches, groups[1:])
    figure.savefig(RESULTS / "benchmark.png", dpi=130)
    plt.close(figure)

    # 单独展示不同运动方式，避免总体均值掩盖匀速场景的代价。
    figure, panels = plt.subplots(1, len(groups), figsize=(15, 5.3), sharey=True)
    figure.subplots_adjust(left=.085, right=.96, top=.75, bottom=.16, wspace=.16)
    figure.text(.064, .895, "哪些运动能预测得更准    /    各组 ADE  (m)", size=20, weight="bold")
    for axis, name, series in zip(panels, NAMES, groups):
        for offset, mode, color in ((-SPACING, "cv", MUTED), (0., "residual", BLUE), (SPACING, "adaptive", GREEN)):
            values = [series[mode]["motion"][key]["ade_m"] for key in MOTIONS]
            axis.barh(np.arange(len(values)) + offset, values, height=SPACING, color=color, label=MODES[mode])
        axis.set_yticks(range(len(MOTIONS)), [MOTION[key] for key in MOTIONS])
        axis.set_title(name)
    first, *_ = panels
    first.invert_yaxis()
    figure.legend(*first.get_legend_handles_labels(), ncol=3, loc="upper right", bbox_to_anchor=(.96, .96))
    figure.savefig(RESULTS / "motion.png", dpi=130)
    plt.close(figure)


if __name__ == "__main__":
    main()
