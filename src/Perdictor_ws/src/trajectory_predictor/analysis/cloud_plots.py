"""同帧真值对照图和全轨迹缺测分布。"""
import argparse
import json

import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np

from cloud_metrics import MAIN_SEED, OUTPUT, PRIMARY
from scene_metrics import ENVIRONMENTS, load
from scene_view import AMBER, ENV, GREEN, MUTED, RESULTS, SHAPE, configure
from perdictor.core.model import HORIZON, SENSOR_STEP_S
from perdictor.simulation.evaluation import collect
from perdictor.simulation.scene import EVALUATION_FRAMES, LANES_M, SHAPES

NAMES = ("原建图观测", "独立点云")
COLORS = (AMBER, GREEN)
MISSED, HIDDEN, SEEN, SWITCH = range(4)
SCHEME = ListedColormap(["#f8c6b9", "#dfe5ec", GREEN, "#30245a"])


def canvas(title: str, subtitle: str):
    """@brief 设置四格图及统计口径。
    @param title 主标题。
    @param subtitle 样本口径说明。
    @return 调用方负责关闭的画布。
    """
    fig = plt.figure(figsize=(15, 9))
    fig.subplots_adjust(left=.075, right=.96, top=.80, bottom=.095, wspace=.20, hspace=.48)
    fig.text(.07, .92, title, size=23, weight="bold")
    fig.text(.07, .87, subtitle, size=12, color=MUTED)
    return fig


def rates(axis, report: dict, name: str):
    """@brief 按形状和标称纵深分别显示两种前端当前匹配率。
    @param[in,out] axis 分组柱状图。
    @param report 同一环境的各链路汇总。
    @param name 环境键名。
    """
    labels = [SHAPE[key] for key in SHAPES] + [f"{depth} m" for depth in LANES_M]
    slots = np.arange(len(labels))
    for variant, color, shift, label in zip(PRIMARY, COLORS, (-.18, .18), NAMES):
        data = report[variant]
        groups = [data["shape"][key] for key in SHAPES] + list(data["lane"].values())
        values = [100 * item["matched"] / item["total"] for item in groups]
        bars = axis.bar(slots + shift, values, width=.34, color=color, label=label)
        axis.bar_label(bars, fmt="%.1f", padding=2, fontsize=10)
    axis.set_title(f"{ENV[name]}    /    当前匹配率  (%)", loc="left")
    axis.axvline(len(SHAPES) - .5, ls="--", color=MUTED, lw=.8)
    axis.set_xticks(slots, labels)
    axis.set_ylim(0, 113)


def benchmark():
    """@brief 从冻结的主种子数据比较观测、各步条件误差和全量成功率。"""
    report = json.loads((OUTPUT / "benchmark.json").read_text())[str(MAIN_SEED)]
    fig = canvas("从目标检出到轨迹预测    /    同一批随机障碍物",
                 "每个环境 2,160 个目标时刻    ·    上排按形状和纵深分别分组    ·    下排使用相同自适应预测权重")
    top, bottom = fig.subplots(2, 2)
    accuracy, success = bottom
    times = np.arange(1, HORIZON + 1) * SENSOR_STEP_S
    for axis, name, style in zip(top, ENVIRONMENTS, ("-", "--")):
        rates(axis, report[name], name)
        for variant, color, label in zip(PRIMARY, COLORS, NAMES):
            data = report[name][variant]
            legend = ENV[name] + " · " + label
            accuracy.plot(times, data["by_step_m"], style, color=color, label=legend, lw=2.4)
            success.plot(times, 100 * np.array(data["within_rate"]), style, color=color, label=legend, lw=2.4)
    handles, labels = next(iter(top)).get_legend_handles_labels()
    fig.legend(handles, labels, ncol=2, loc="upper right", bbox_to_anchor=(.96, .96))
    accuracy.set_title("已有观测匹配    /    各步平均三维误差  (m)", loc="left")
    success.set_title("全量时刻    /    匹配且误差 ≤ 0.5 m  (%)", loc="left")
    for axis in bottom:
        axis.set_xlabel("预测时长  (s)")
        axis.set_ylim(bottom=0)
        axis.set_xticks(times)
    accuracy.legend(loc="upper left", fontsize=10)
    success.legend(loc="upper right", fontsize=10)
    fig.savefig(OUTPUT / "benchmark.png", dpi=130)
    plt.close(fig)


def timeline():
    """@brief 全部真值机会逐格显示，不使用外推填补缺测或屏蔽换号。"""
    fig = canvas("逐帧追踪    /    12 场 × 3 个目标",
                 "绿色  当前匹配      深紫  换 ID      浅红  有回波未匹配      灰色  无回波      ｜      每场从上到下依次为近、中、远通道")
    rows = fig.subplots(2, 2)
    fig.subplots_adjust(hspace=.33, wspace=.16, top=.81)
    for panels, name in zip(rows, ENVIRONMENTS):
        for axis, root, title in zip(panels, (RESULTS, OUTPUT), NAMES):
            runs = load(root / f"{name}_adaptive.json.gz")["runs"]
            tracks = []
            for run in runs:
                samples = collect(run, "mapping")
                codes = []
                for item in samples:
                    code = HIDDEN if item.echoes == 0 else MISSED
                    if item.error_m is not None:
                        code = SWITCH if item.switched else SEEN
                    codes.append(code)
                tracks.extend(np.array(codes).reshape(EVALUATION_FRAMES, len(SHAPES)).T)
            axis.grid(False)
            axis.imshow(tracks, cmap=SCHEME, aspect="auto", interpolation="nearest", vmin=MISSED, vmax=SWITCH)
            for index in range(1, len(runs)):
                axis.axhline(index * len(SHAPES) - .5, lw=.6, color="white")
            ticks = np.arange(len(runs)) * len(SHAPES) + (len(SHAPES) - 1) / 2
            axis.set_yticks(ticks, np.arange(1, len(runs) + 1), fontsize=9)
            axis.set_ylabel("场次")
            axis.set_title(ENV[name] + "    /    " + title, loc="left")
            axis.set_xlabel("帧号")
    fig.savefig(OUTPUT / "tracking.png", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--font", required=True)
    configure(parser.parse_args().font)
    benchmark()
    timeline()
