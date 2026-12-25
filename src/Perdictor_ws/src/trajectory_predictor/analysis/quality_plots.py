"""按样本量加权重建两批历史对照，新增留出轨迹在报告中单列。"""
import argparse
import json

import matplotlib.pyplot as plt
import numpy as np

from quality_metrics import MAIN_SEED, CHECK_SEED, OUTPUT, PRIMARY
from scene_view import configure, GREEN, AMBER, INK, BLUE, MUTED
from perdictor.core.model import HORIZON, SENSOR_STEP_S
from perdictor.core.quality import QUANTILE

TIMES_S = np.arange(1, HORIZON + 1) * SENSOR_STEP_S
LABELS = ("上版稀疏前端", "质量感知方案")


def weighted(groups: list, key: str, count: str = "count") -> np.ndarray:
    """@brief 使用实际命中轨迹数合并两组均值。
    @param groups 同场地和指标的两个种子。
    @param key 各时间步的均值字段。
    @param count 该均值对应的分母键。
    @return 按样本加权的时间序列。
    """
    return np.average([item[key] for item in groups], weights=[item[count] for item in groups], axis=0)


def detection(axis, forest: list):
    """@brief 并列展示误报和极少回波实测数，便于判断筛选代价。
    @param[in,out] axis 计数子图。
    @param forest 两路实验的森林汇总。
    """
    width = .34
    for tag, label, color, offset in zip(PRIMARY, LABELS, (AMBER, GREEN), (-width / 2, width / 2)):
        extras = sum(row[tag]["extra"] for row in forest)
        hits = sum(row[tag]["sparse"]["matched"] for row in forest)
        bars = axis.bar(np.arange(2) + offset, [extras, hits], width, label=label, color=color)
        for bar in bars:
            axis.text(bar.get_x() + width / 2, bar.get_height() + 4, str(bar.get_height()),
                      color=color, weight="bold", ha="center")
    total = sum(row["baseline"]["sparse"]["total"] for row in forest)
    axis.set_xticks(np.arange(2))
    axis.set_xticklabels(["误报  ↓", f"1–6 回波命中  ↑   /  {total}"])
    axis.set_ylim(bottom=0., top=axis.get_ylim()[-1] * 1.30)
    axis.set_ylabel("目标时刻数")
    axis.legend(loc="upper left")


def curves(axis, series: list, unit: str):
    """@brief 使用相同预测时间轴展示多条曲线。
    @param[in,out] axis 目标面板。
    @param series 含标签、颜色和纵轴数值的系列。
    @param unit 纵轴量纲与含义。
    """
    for item in series:
        axis.plot(TIMES_S, item["values"], label=item["label"], lw=2.6,
                  color=item["color"], marker="o", ms=4)
    axis.set(xlabel="预测时长 (s)", ylabel=unit, xticks=TIMES_S)
    axis.legend(loc="best", fontsize=10)


def plot(report: dict):
    """@brief 绘制原双种子上的筛选、配对误差及预测校准。
    @param report 通过同输入核查的指标字典。
    """
    samples = [report[str(seed)] for seed in (MAIN_SEED, CHECK_SEED)]
    forest = [item["forest"] for item in samples]
    fig, axes = plt.subplots(2, 2, figsize=(13.4, 9))
    fig.subplots_adjust(left=.078, right=.969, bottom=.115, top=.83, wspace=.23, hspace=.5)
    fig.text(.055, .935, "移动无人机  /  质量感知轨迹预测", fontsize=22, weight="bold")
    fig.text(.056, .884, "历史双种子  2301 + 92173    ·    每场地 24 场    ·    10 Hz    ·    仅在当前有回波时一对一匹配，外推不算命中",
             color=MUTED, fontsize=12)
    left, right, lower, radius = axes.flat
    detection(left, forest)
    common = sum(row["paired"]["baseline"]["matched"] for row in forest)
    error = [dict(label=label, color=color, values=weighted([row["paired"][tag] for row in forest],
                                                          "by_step_m", "matched"))
             for tag, label, color in zip(PRIMARY, LABELS, (AMBER, GREEN))]
    curves(right, error, "三维误差 (m)")

    # 单步覆盖与同一组半径宽度必须同时报告，避免只用大区间提高覆盖。
    groups = {"森林": [row["full"]["intervals"] for row in forest],
              "开阔场": [row["arena"]["full"]["intervals"] for row in samples],
              "森林 1–6 回波": [row["full"]["sparse_intervals"] for row in forest]}
    colors = (GREEN, BLUE, AMBER)
    lower.axhline(100 * QUANTILE, color=MUTED, ls="--")
    curves(lower, [dict(label=name, color=color, values=100 * weighted(group, "by_step"))
                   for (name, group), color in zip(groups.items(), colors)], "实际覆盖率 (%)")
    curves(radius, [dict(label=name, color=color, values=weighted(group, "radius_m"))
                    for (name, group), color in zip(groups.items(), colors)], "平均半径 (m)")

    titles = ("森林  /  误报与稀疏命中", f"森林  /  共同命中的 {common:,} 个目标时刻",
              "逐步覆盖率  /  虚线为 90% 目标", "逐步不确定性  /  三维中心误差球")
    for axis, title in zip(axes.flat, titles):
        axis.set_title(title, color=INK, loc="left", weight="bold")
    fig.text(.055, .026, "覆盖率只统计已命中的目标。预测球不包含目标尺寸，逐步覆盖率与整条轨迹同时落入的比例不同。",
             color=MUTED)
    fig.savefig(OUTPUT / "benchmark.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--font", required=True)
    options = parser.parse_args()
    configure(options.font)
    plot(json.loads((OUTPUT / "benchmark.json").read_text()))
