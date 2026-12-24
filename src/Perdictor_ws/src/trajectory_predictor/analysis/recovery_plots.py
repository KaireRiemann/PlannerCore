"""从严格配对的 ROS 回放生成森林有回波检出率与全部轨迹时间线。"""
import argparse
import json

from matplotlib import pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np

from recovery_metrics import MAIN_SEED, OUTPUT, PRIMARY, timeline
from scene_metrics import load
from scene_view import GREEN, INK, MUTED, RED, configure
from perdictor.simulation.scene import SENSOR_STEP_S

TITLES = {"previous": "原移动前端", "full": "时序分类与遮挡重捕获"}
ABSENT = "#dce5ef"
MISSED = "#f7ab72"


def recall(axis, group: dict):
    """@brief 对相同真值点数的目标帧比较实测检出率。
    @param[in,out] axis 共享百分比纵轴的子图。
    @param group 森林多方案汇总字典。
    """
    bins = group["full"]["echo_bins"]
    positions = np.arange(len(bins))
    bounds = list(map(int, bins))
    names = [f"{left}–{right - 1}" for left, right in zip(bounds, bounds[1:])]
    names.append(f"≥{bounds[-1]}")
    labels = [f"{name} 点\n{item['total']} 帧" for name, item in zip(names, bins.values())]

    # 每个区间使用含回波的真值帧数作为分母，空桶不标数值。
    for tag, color, shift in zip(PRIMARY, (MUTED, GREEN), (-.19, .19)):
        items = group[tag]["echo_bins"].values()
        rates = [100 * item["matched"] / item["total"] if item["total"] else None for item in items]
        bars = axis.bar(positions + shift, [value or 0 for value in rates], width=.36, color=color, label=TITLES[tag])
        for bar, rate in zip(bars, rates):
            if rate is not None:
                axis.text(bar.get_x() + bar.get_width() / 2, rate + 2, f"{rate:.1f}",
                          fontsize=10, color=color, weight="bold", ha="center")
    axis.set(xticks=positions, xticklabels=labels, ylim=(0, 112), ylabel="有回波检出率  (%)")
    axis.grid(axis="x", visible=False)
    axis.legend(loc="upper left", ncol=2, fontsize=10)


def raster(axis, tag: str):
    """@brief 每行一个目标，红点标出相邻实测匹配发生换号的时刻。
    @param[in,out] axis 同时间轴的事件子图。
    @param tag 配对实验标记。
    """
    runs = load(OUTPUT / f"forest_{tag}.json.gz")["runs"]
    tracks = [track for run in runs for track in timeline(run)]
    codes = np.array([[2 if key is not None else int(count > 0)
                       for key, count in zip(track["ids"], track["echoes"])] for track in tracks])
    height, width = codes.shape
    count = len(runs[0]["objects"])
    axis.grid(False)
    axis.imshow(codes, aspect="auto", cmap=ListedColormap([ABSENT, MISSED, GREEN]), vmin=0, vmax=2,
                extent=(0, width * SENSOR_STEP_S, height, 0), interpolation="nearest")
    for row, track in enumerate(tracks):
        observations = [(slot, key) for slot, key in enumerate(track["ids"]) if key is not None]
        for (_, prior), (slot, current) in zip(observations, observations[1:]):
            if current != prior:
                axis.scatter((slot + .5) * SENSOR_STEP_S, row + .5, color=RED, s=28,
                             edgecolors="white", linewidths=.7)
    for start in range(count, height, count):
        axis.axhline(start, color="white", lw=1.2)
    axis.set(yticks=np.arange(count / 2, height, count), yticklabels=range(1, len(runs) + 1),
             xlabel="动态段时间  (s)", ylabel="场次")
    axis.set_title(TITLES[tag], loc="left", weight="bold")


def plot():
    """@brief 仅从主种子完整的森林记录生成对照图。"""
    group = json.loads((OUTPUT / "benchmark.json").read_text())[str(MAIN_SEED)]["forest"]
    fig = plt.figure(figsize=(13.4, 10.1))
    layout = fig.add_gridspec(2, 2, height_ratios=(1, 1.4), left=.08, right=.97,
                              top=.865, bottom=.085, wspace=.17, hspace=.49)
    fig.text(.053, .935, "森林移动视点   /   回波稀疏时，能否继续跟踪？", fontsize=21, weight="bold")
    fig.text(.054, .894, "同一飞行路线与随机障碍物    ·    按每个目标的真实回波数分组    ·    仅计实测匹配，缺测外推不加分", color=MUTED)
    recall(fig.add_subplot(layout[0, :]), group)
    for column, tag in enumerate(PRIMARY):
        raster(fig.add_subplot(layout[1, column]), tag)
    fig.text(.055, .512, "逐目标时间线    /    每场 3 行", color=INK, weight="bold")
    for index, (label, color) in enumerate(zip(("零回波", "有回波漏检", "实测匹配", "换号"),
                                                (ABSENT, MISSED, GREEN, RED))):
        left = .385 + .135 * index
        fig.text(left, .512, "●" if color == RED else "■", color=color, fontsize=14)
        fig.text(left + .02, .512, label, color=MUTED)
    fig.savefig(OUTPUT / "benchmark.png", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--font", required=True)
    configure(parser.parse_args().font)
    plot()
