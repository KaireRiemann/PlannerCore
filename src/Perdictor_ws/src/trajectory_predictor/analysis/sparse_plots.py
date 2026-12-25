"""从已核验的双种子数据绘制稀疏分层及两次长遮挡实例。"""
import argparse
import json

from matplotlib import pyplot as plt
import numpy as np

from sparse_metrics import CHECK_SEED, MAIN_SEED, OUTPUT, PRIMARY, SPARSE_LIMIT, timeline
from scene_view import BLUE, GREEN, INK, MUTED, AMBER, SHAPE, configure
from scene_metrics import load
from perdictor.simulation.scene import SENSOR_STEP_S

SEEDS = (MAIN_SEED, CHECK_SEED)
NAMES = {"baseline": "上版", "full": "本版"}
COLORS = {"baseline": MUTED, "full": GREEN}
EXAMPLE_EPISODE = 10
EXAMPLE_TARGET = 2
SHADE = "#e3edf5"


def plot_counts(axis, groups: list):
    """@brief 合并两批相同背景的随机障碍物，逐个回波桶绘制检出率。
    @param[in,out] axis 检出率坐标轴。
    @param groups 森林实验列表，各组均包含新旧方案。
    """
    sizes = np.arange(1, SPARSE_LIMIT + 1)
    for tag, shift in zip(PRIMARY, (-.19, .19)):
        bins = [[group[tag]["counts"][str(size)] for group in groups] for size in sizes]
        totals = np.array([sum(item["total"] for item in bucket) for bucket in bins])
        hits = np.array([sum(item["hits"] for item in bucket) for bucket in bins])
        rates = hits * 100 / np.maximum(totals, 1)
        axis.bar(sizes + shift, rates, width=.36, color=COLORS[tag], label=NAMES[tag])
        for size, rate in zip(sizes, rates):
            axis.text(size + shift, rate + 2, f"{rate:.1f}", color=COLORS[tag],
                      ha="center", weight="bold", fontsize=10)
    axis.set(ylim=(0, 81), xticks=sizes, ylabel="检出率  (%)",
             xticklabels=[f"{size} 点\n{total} 帧" for size, total in zip(sizes, totals)])
    axis.grid(axis="x", visible=False)
    axis.set_title(f"当帧真实回波数    /    {totals.sum()} 个稀疏目标时刻", loc="left", weight="bold")
    axis.legend(ncol=2, loc="upper left")


def plot_events(axis, groups: list):
    """@brief 对照所有长遮挡和遮挡前双方都已跟踪的子集。
    @param[in,out] axis 保号率画布。
    @param groups 两个种子的森林报告。
    """
    axis.set_title("长遮挡结束后    /    恢复相同 ID", loc="left", weight="bold")
    for row, key in enumerate(("blocked", "common")):
        for tag, shift in zip(PRIMARY, (-.19, .19)):
            events = [group[tag][key]["long"] for group in groups]
            hits = sum(item["same"] for item in events)
            total = sum(item["total"] for item in events)
            rate = 100 * hits / max(total, 1)
            axis.barh(row + shift, rate, color=COLORS[tag], height=.32)
            axis.text(rate + 1, row + shift, f"{hits}/{total}   {rate:.1f}%", color=COLORS[tag],
                      va="center", fontsize=10, weight="bold")
    axis.set(yticks=[0, 1], yticklabels=["全部", "共同跟踪"], xlim=(0, 80), xlabel="同 ID 恢复率  (%)")
    axis.invert_yaxis()
    axis.grid(axis="y", visible=False)


def example(axis, group: dict):
    """@brief 每个实测匹配画一格，按真值标注连续遮挡，轨迹编号按各自算法读取。
    @param[in,out] axis 共用时间轴的实例画布。
    @param group 开发种子的森林实验。
    """
    cases = [case for case in group["full"]["long_cases"]
             if case["episode"] == EXAMPLE_EPISODE and case["target"] == EXAMPLE_TARGET]
    for case in cases:
        start_s = case["start"] * SENSOR_STEP_S
        duration_s = case["frames"] * SENSOR_STEP_S
        axis.axvspan(start_s, start_s + duration_s, color=SHADE, lw=0)
        axis.text(start_s + duration_s / 2, 1.55, f"遮挡 {duration_s:.1f} s", ha="center", color=BLUE)

    # 只画几何匹配通过的实测 ID，时间线上保留重现后的漏检。
    for tag, height in zip(PRIMARY, (1, 0)):
        run = load(OUTPUT / f"forest_{tag}.json.gz")["runs"][EXAMPLE_EPISODE]
        track = timeline(run)[EXAMPLE_TARGET]
        keys = track["ids"]
        previous = None
        for index, (count, key) in enumerate(zip(track["echoes"], keys)):
            if not count:
                previous = None
                continue
            left_s = index * SENSOR_STEP_S
            color = COLORS[tag] if key is not None else AMBER
            axis.barh(height, SENSOR_STEP_S, left=left_s, height=.35, color=color, ec="white", lw=.5)
            if key is not None and previous != key:
                axis.text(left_s, height + .29, f"#{key}", color=color, weight="bold")
            previous = key
    shape = SHAPE[run["objects"][EXAMPLE_TARGET]["shape"]]
    axis.set_title(f"第 {EXAMPLE_EPISODE + 1} 场  ·  {shape}    /    每格 0.1 s，橙色表示有回波但未匹配", loc="left",
                   weight="bold")
    axis.set(yticks=[1, 0], yticklabels=list(NAMES.values()), ylim=(-.45, 1.95),
             xlim=(0, len(keys) * SENSOR_STEP_S), xlabel="场内时间  (s)")
    axis.grid(axis="y", visible=False)


def plot():
    """@brief 对照主任务指标和误报代价，百分比统一按目标时刻或真实事件汇总。"""
    data = json.loads((OUTPUT / "benchmark.json").read_text())
    groups = [data[str(seed)]["forest"] for seed in SEEDS]
    fig = plt.figure(figsize=(14, 8.6))
    grid = fig.add_gridspec(2, 2, width_ratios=(1.45, 1), height_ratios=(1.45, 1),
                            left=.075, right=.96, top=.785, bottom=.115, hspace=.67, wspace=.24)
    fig.text(.043, .916, "森林飞行    /    稀疏回波检出与遮挡后身份恢复", fontsize=21, weight="bold", color=INK)
    fig.text(.045, .859, "两批随机轨迹   ·   同一雷达航线   ·   零回波期间不计外推   ·   长遮挡要求至少 8 帧均有被挡光束", color=MUTED)
    plot_counts(fig.add_subplot(grid[0, 0]), groups)
    plot_events(fig.add_subplot(grid[0, 1]), groups)
    example(fig.add_subplot(grid[1, :]), data[str(MAIN_SEED)]["forest"])
    values = [sum(group[tag]["extra"] for group in groups) for tag in PRIMARY]
    fig.text(.045, .023, f"森林误报合计    {values[0]} → {values[1]}      ·      编号只在同一行内比较，浅蓝区间由激光束首交复核。", color=MUTED)
    fig.savefig(OUTPUT / "benchmark.png", dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--font", required=True)
    configure(parser.parse_args().font)
    plot()
