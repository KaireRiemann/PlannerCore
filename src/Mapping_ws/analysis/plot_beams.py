"""从 beam_audit.py 生成的两张表重绘三视点实验。"""
from pathlib import Path
import argparse

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

INK = "#182f47"
PURPLE = "#7643c1"
GREEN = "#00836d"
BLUE = "#397eb9"
AMBER = "#cd6812"
DORMANT = 2
RESOLVED = 3
PLUS_X = 1
BEFORE = 70
REVEAL = BEFORE + 1
DROPOUT = 11
VIEW_PERIOD = 20


def timeline(axis, frames):
    """@brief 显示全部方向的休眠存量和旧面累计获得实际增益的数量。
    @param axis 收入曲线的坐标轴。
    @param frames 按帧升序的统计表，含首个失效帧和第 70 帧。
    """
    phases = ["视点 A   ·   y = 0 m", "视点 B   ·   +1.5 m", "视点 C   ·   −1.5 m", "背景可见"]
    for index, title in enumerate(phases):
        start = DROPOUT + index * VIEW_PERIOD
        stop = min(frames["frame"][-1] + 1, start + VIEW_PERIOD)
        color = ["#f0f5fa", "#e6eff7", "#f4effc", "#e3f5ef"][index]
        axis.axvspan(start - 0.5, stop - 0.5, color=color, lw=0)
        axis.text((start + stop - 1) / 2, 244, title, ha="center", fontsize=11, color=INK)

    for field, color, name in [("dormant", PURPLE, "当前休眠面"),
                               ("recovered", GREEN, "第 70 帧休眠面中累计取得增益并退出休眠")]:
        selected = frames if field == "dormant" else frames[frames["frame"] >= BEFORE]
        axis.step(selected["frame"], selected[field], where="mid", lw=2.8, color=color, label=name)
        axis.text(frames["frame"][-1] + 1, frames[field][-1], f"{frames[field][-1]:.0f}",
                  color=color, weight="bold", va="center", fontsize=12)
    peak = frames[frames["frame"] == BEFORE]["dormant"].item()
    axis.text(BEFORE - 1, peak + 9, f"{peak:.0f}", ha="right", color=PURPLE, fontsize=12)
    axis.set(xlim=(DROPOUT - 0.5, frames["frame"][-1] + 0.5), ylim=(-10, 272),
             xticks=[11, 20, 30, 40, 50, 60, 70, 80], yticks=[0, 50, 100, 150, 200])
    axis.set_ylabel("有向面数量")
    axis.set_xlabel("扫描帧", labelpad=1)
    axis.grid(axis="y", color="white", lw=1)
    axis.legend(loc="upper left", bbox_to_anchor=(-0.01, 0.84), frameon=False, fontsize=10)


def compare(figure, faces):
    """@brief 固定第 70 帧的 +X 面，通过三维坐标与方向匹配下一帧，禁止计入新面。
    @param figure 包含上下两部分的画布。
    @param faces 两帧全部有向面的中心（米）、法向编号、状态与实际增益。
    """
    snapshots = {}
    for frame in (BEFORE, REVEAL):
        selected = faces[(faces["direction"] == PLUS_X) & (faces["frame"] == frame)]
        snapshots[frame] = {(row["x"], row["y"], row["z"]): row for row in selected}
    for frame, left in [(BEFORE, 0.075), (REVEAL, 0.555)]:
        axis = figure.add_axes([left, 0.165, 0.397, 0.23])
        counts = {BLUE: 0, PURPLE: 0, GREEN: 0, AMBER: 0}
        for identity in snapshots[BEFORE]:
            face = snapshots[frame][identity]
            color = BLUE
            if face["status"] == DORMANT:
                color = PURPLE
            elif face["status"] == RESOLVED:
                color = GREEN
            elif face["gain"] > 0:
                color = AMBER
            axis.scatter(face["y"], face["z"], s=86, color=color, marker="s", linewidth=0)
            counts[color] += 1

        title = f"第 {frame} 帧    休眠 {counts[PURPLE]} 面"
        if frame == REVEAL:
            title += f"   ·   已解决 {counts[GREEN]}   ·   重新活跃 {counts[AMBER]}"
        axis.set_title(title, loc="left", color=INK, fontsize=11, pad=6)
        axis.set(xlim=(-3.4, 3.4), ylim=(0.95, 3.85), yticks=[1, 2, 3], facecolor="#f3f6f9")
        axis.set_xlabel("Y (m)", labelpad=0)
        axis.set_ylabel("Z (m)", labelpad=1)


def main():
    """@brief 读取实验目录的 CSV，将中文对照图输出到同目录。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("report", type=Path)
    report = parser.parse_args().report
    frames = np.genfromtxt(report / "frames.csv", names=True, delimiter=",")
    faces = np.genfromtxt(report / "faces.csv", names=True, delimiter=",")
    plt.rcParams.update({"font.family": "Noto Sans CJK JP", "axes.spines.top": False,
                         "axes.spines.right": False, "axes.edgecolor": "#9daebe",
                         "axes.labelcolor": INK, "xtick.color": INK, "ytick.color": INK})
    figure = plt.figure(figsize=(12, 8), dpi=140)
    figure.text(0.075, 0.934, "三视点无回波实验", fontsize=20, weight="bold", color=INK)
    figure.text(0.938, 0.94, "MARSIM    /    MID-360    /    10 Hz", ha="right", color=BLUE)
    timeline(figure.add_axes([0.075, 0.555, 0.86, 0.335]), frames)
    figure.text(0.075, 0.455, "同一批 +X 前沿面在背景出现前后的变化", color=INK,
                weight="bold", fontsize=13)
    for x, color, label in [(0.55, BLUE, "活跃"), (0.635, PURPLE, "休眠"),
                            (0.72, GREEN, "已解决"), (0.825, AMBER, "重新活跃")]:
        figure.text(x, 0.455, "■ " + label, color=color, fontsize=10)
    compare(figure, faces)
    lost = frames[(frames["frame"] >= DROPOUT) & (frames["frame"] <= BEFORE)]
    note = (f"第 {DROPOUT}–{BEFORE} 帧    |    无回波 {lost['no_return'].sum():,.0f} 束"
            f"    ·    清除票 {lost['clear'].sum():.0f}    ·    测试板占据格保持不变"
            f"    粗层 {lost['panel_coarse'].min():.0f} 格，细层 {lost['panel_fine'].min():.0f} 格")
    figure.text(0.075, 0.038, note, color=INK, fontsize=11)
    figure.savefig(report / "summary.png")


if __name__ == "__main__":
    main()
