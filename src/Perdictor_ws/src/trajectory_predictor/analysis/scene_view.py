"""从实测 ROS 输出绘制同步回放，所有预测值均直接读取，不再运行模型。"""
import argparse

from pathlib import Path

import matplotlib as mpl
import matplotlib.font_manager as fonts
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import FFMpegWriter
from matplotlib.patches import Circle, Rectangle
from scene_metrics import ENVIRONMENTS, load

from perdictor.core.model import HORIZON, SENSOR_STEP_S
from perdictor.io.scene import scans
from perdictor.simulation.rays import arena, render
from perdictor.simulation.scene import (
    EVALUATION_FRAMES, ORIGIN_M, WARMUP, X, Y, Z, Obstacle,
)

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results" / "random"
BAG = ROOT / "../../../Planner_ws/runs/forest/lidar3/forest.bag"
INK = "#152d46"
GREEN = "#008374"
AMBER = "#d45c13"
BLUE = "#2863ae"
MUTED = "#506881"
RED = "#b82e64"
ENV = {"arena": "开阔场", "forest": "森林"}
SHAPE = dict(box="箱体", cylinder="圆柱", sphere="球体")
MOTION = dict(cross="匀速横穿", swerve="连续变向", restart="停顿折返", wander="随机变速")
MODES = dict(cv="匀速", direct="直接回归", residual="纯残差", adaptive="自适应")
COLORS = dict(cv=MUTED, direct=BLUE, residual=AMBER, adaptive=GREEN)
PREVIEW_EPISODE = 3
PREVIEW_FRAME = 24
DISPLAY_HALF_M = 1.3
PANEL_TOP = .81


def panel(axis, name: str):
    """@brief 设置两路共用的等比例俯视坐标系。
    @param[in,out] axis 独占绘图区。
    @param name 背景环境键名。
    """
    axis.set(xlim=(-.4, 7.3), ylim=(-4.3, 4.3), xlabel="X  (m)", ylabel="Y  (m)")
    axis.set_aspect("equal")
    axis.set_title(ENV[name] + "     /     世界系俯视", loc="left", color=INK)
    axis.scatter(ORIGIN_M[X], ORIGIN_M[Y], marker=">", color=INK, s=80, zorder=5)


def paths(axis, record: dict, color: str):
    """@brief 按原始消息顺序展示全部预测，包括未匹配候选。
    @param[in,out] axis 俯视绘图区。
    @param record 当前 ROS 批次。
    @param color 当前链路的轨迹颜色。
    """
    for item in record["observed"]:
        path = np.array([item["center"], *item["future"]])
        axis.plot(path[:, X], path[:, Y], color=color, lw=2.3, zorder=4)
        axis.scatter(*path[-1, :Z], s=30, color=color, zorder=5)
        if color == AMBER:
            axis.text(*path[0, :Z], f"  #{item['id']}", color=AMBER, fontsize=11, weight="bold", zorder=6, clip_on=True)
    for item in record["coasts"]:
        axis.scatter(*item["center"][:Z], marker="X", color=RED, s=70, zorder=5)


def solids(axis, objects: list, frame: int):
    """@brief 按实际半轴画箱体与圆截面，实线为历史，虚线为未来真值。
    @param[in,out] axis 俯视绘图区。
    @param objects 本场景的有序真值对象。
    @param frame 当前动态段采样号。
    """
    for body in objects:
        center = body.centers_m[frame]
        half = body.half_m
        if body.shape == "box":
            patch = Rectangle(center[:Z] - half[:Z], 2 * half[X], 2 * half[Y])
        else:
            patch = Circle(center[:Z], half[X])
        patch.set(facecolor="#d1e6ff", edgecolor=BLUE, alpha=.68, linewidth=1.5)
        axis.add_patch(patch)
        history = body.centers_m[:frame + 1]
        future = body.centers_m[frame:frame + HORIZON + 1]
        axis.plot(history[:, X], history[:, Y], lw=1.1, color=BLUE, alpha=.55)
        axis.plot(future[:, X], future[:, Y], "--", lw=2., color=INK, zorder=6)
        axis.text(center[X], center[Y] - half[Y] - .24, SHAPE[body.shape], ha="center",
                  color=BLUE, fontsize=10, clip_on=True)


def scene(axis, run: dict, frame: int, background: np.ndarray):
    """@brief 由原始真值重建仅用于显示的激光回波，校验每个目标截获束数。
    @param[in,out] axis 当前视口。
    @param run 一段完整 ROS 实验。
    @param frame 当前采样帧。
    @param background 当前时刻的背景扫描，世界系米。
    """
    objects = [Obstacle(body["id"], body["shape"], body["motion"], np.asarray(body["half"]),
                        np.asarray(body["centers"])) for body in run["objects"]]
    row = run["frames"][frame + WARMUP]
    cloud = render(background, objects, frame)
    if row["echoes"] != {str(key): count for key, count in cloud.counts.items()}:
        raise ValueError("Background or scene changed")
    points = cloud.points_m
    visible = points[np.abs(points[:, Z] - ORIGIN_M[Z]) < DISPLAY_HALF_M]
    axis.scatter(visible[:, X], visible[:, Y], color="#94a8bc", s=2, alpha=.52, zorder=1)
    solids(axis, objects, frame)
    paths(axis, row["oracle"], GREEN)
    paths(axis, row["mapping"], AMBER)


def playback(video: bool):
    """@brief 同一时刻显示两环境，视频遍历所有有完整未来真值的评估帧。
    @param video 为真时另存 10 Hz MP4，否则仅输出固定时刻预览。
    """
    runs = {key: load(RESULTS / f"{key}_adaptive.json.gz")["runs"] for key in ENVIRONMENTS}
    forest = scans(BAG)
    fig, axes = plt.subplots(1, 2, figsize=(12.8, 7.2))
    fig.subplots_adjust(left=.06, right=.97, top=PANEL_TOP, bottom=.13, wspace=.12)
    title = fig.text(.085, .93, "", size=18, weight="bold")
    for location, color, label in ((.085, INK, "黑色虚线   未来真值"), (.29, GREEN, "准确中心输入"),
                                   (.47, AMBER, "点云跟踪输入及 ID"), (.69, RED, "×   仅外推"), (.82, BLUE, "实体与历史")):
        fig.text(location, .875, label, color=color, size=12)
    footer = fig.text(.5, .026, "", ha="center", color=MUTED)
    writer = FFMpegWriter(fps=round(1 / SENSOR_STEP_S), codec="libx264",
                          extra_args=["-pix_fmt", "yuv420p", "-crf", "19", "-threads", "4", "-movflags", "+faststart"])
    if video:
        writer.setup(fig, str(RESULTS / "random_scene.mp4"), dpi=100)
    try:
        for episode, run in enumerate(runs["arena"]):
            footer.set_text("       ".join(SHAPE[item["shape"]] + "  /  " + MOTION[item["motion"]] for item in run["objects"]))
            for frame in range(EVALUATION_FRAMES):
                preview = episode == PREVIEW_EPISODE and frame == PREVIEW_FRAME
                if not video and not preview:
                    continue
                title.set_text(f"随机障碍物   /   场景 {episode + 1:02d}      {frame * SENSOR_STEP_S:.1f} s       ·       预测未来 1.2 s")
                for name, axis in zip(ENVIRONMENTS, axes):
                    axis.clear()
                    panel(axis, name)
                    background = arena(frame + WARMUP) if name == "arena" else forest[frame % WARMUP]
                    scene(axis, runs[name][episode], frame, background)
                if preview:
                    fig.savefig(RESULTS / "preview.png", dpi=130)
                if video:
                    writer.grab_frame()
    finally:
        if video:
            writer.finish()
        plt.close(fig)


def configure(font: str):
    """@brief 注册中文字体并保持所有对照图的坐标轴样式一致。
    @param font 可读取的字体路径。
    """
    fonts.fontManager.addfont(font)
    mpl.rcParams.update({"font.family": fonts.FontProperties(fname=font).get_name(), "axes.unicode_minus": False,
                         "font.size": 11, "text.color": INK, "axes.edgecolor": "white", "axes.labelcolor": MUTED,
                         "axes.titlepad": 10, "axes.grid": True, "grid.color": "#e7edf3", "axes.axisbelow": True,
                         "xtick.color": MUTED, "ytick.color": MUTED, "legend.frameon": False,
                         "xtick.major.size": 0, "ytick.major.size": 0})


def main():
    """@brief 用于回放的命令行入口，缺少字体或本地录包时拒绝绘制。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("--font", required=True)
    parser.add_argument("--video", action="store_true")
    options = parser.parse_args()
    configure(options.font)
    playback(options.video)


if __name__ == "__main__":
    main()
