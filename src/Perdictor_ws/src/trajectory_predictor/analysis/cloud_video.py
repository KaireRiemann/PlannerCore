"""冻结的 ROS 两路对照回放，同一原始扫描对齐同一时刻。"""
import argparse
import zlib

import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
import numpy as np

from scene_metrics import ENVIRONMENTS, load
from scene_view import (
    AMBER, BAG, BLUE, DISPLAY_HALF_M, ENV, GREEN, INK, MOTION, MUTED, RED, RESULTS,
    SHAPE, configure, panel, solids,
)
from perdictor.core.model import SENSOR_STEP_S
from perdictor.io.scene import scans
from perdictor.simulation.evaluation import match, visible_match
from perdictor.simulation.rays import arena, render
from perdictor.simulation.scene import EVALUATION_FRAMES, ORIGIN_M, WARMUP, X, Y, Z, Obstacle

OUTPUT = RESULTS.parent / "cloud"
SNAPSHOT_EPISODE = 3
SNAPSHOT_FRAME = 24
SOURCES = ("原建图观测", "独立点云前端")


def visible_points(background: np.ndarray, run: dict, frame: int) -> np.ndarray:
    """@brief 重建显示点并与 ROS 点云字节校验值比对。
    @param background 世界系背景回波（米）。
    @param run 新前端原始记录。
    @param frame 当前动态帧号。
    @return 雷达附近高度带内的点，输入不一致时终止视频生成。
    """
    objects = bodies(run)
    scan = render(background, objects, frame)
    checksum = zlib.crc32(scan.points_m.astype("<f4").tobytes())
    if checksum != run["frames"][WARMUP + frame]["cloud_crc32"]:
        raise ValueError("Replay scan mismatch")
    points = scan.points_m
    return points[np.abs(points[:, Z] - ORIGIN_M[Z]) < DISPLAY_HALF_M]


def bodies(run: dict) -> list:
    """@brief 将一次回放的真值还原为世界系几何体。
    @param run 存档中一个场次。
    @return 当前场次的真实形状、尺寸和轨迹。
    """
    return [Obstacle(obj["id"], obj["shape"], obj["motion"], np.asarray(obj["half"]),
                     np.asarray(obj["centers"])) for obj in run["objects"]]


def draw(axis, run: dict, frame: int, cloud: np.ndarray, color: str, flight: bool = False):
    """@brief 展示所有已发布轨迹和外推，右上角独立统计当前帧的几何匹配。
    @param[in,out] axis 复用的俯视画布。
    @param run 本侧 ROS 运行记录。
    @param frame 当前场次帧号。
    @param cloud 显示高度带中的世界系点（米）。
    @param color 该链路预测线颜色。
    @param flight 飞行回放显示航线并要求目标有回波才能匹配。
    """
    for artist in [*axis.lines, *axis.collections, *axis.patches, *axis.texts]:
        artist.remove()
    axis.scatter(cloud[:, X], cloud[:, Y], s=2, color="#95a9bd", alpha=.55, zorder=1)
    row = run["frames"][frame + WARMUP]
    if flight:
        route = np.asarray([sample["origin_m"] for sample in run["frames"][:frame + WARMUP + 1]])
        axis.plot(route[:, X], route[:, Y], color=RED, lw=1.8)
        heading = (3, 0, np.degrees(row["yaw_rad"]) - 90.)
        axis.scatter(*row["origin_m"][:Z], marker=heading, color=RED, s=150, zorder=7)
    else:
        axis.scatter(ORIGIN_M[X], ORIGIN_M[Y], marker=">", color=INK, s=90, zorder=5)
    solids(axis, bodies(run), frame)

    # 只画实际结果，未匹配的预测同样显示，避免用真值掩盖误检。
    record = run["frames"][frame + WARMUP]["mapping"]
    for item in record["observed"]:
        path = np.array([item["center"], *item["future"]])
        axis.plot(path[:, X], path[:, Y], color=color, lw=3, zorder=4)
        axis.scatter(*path[0, :Z], color=color, s=45, zorder=7)
        axis.scatter(*path[-1, :Z], edgecolor=color, facecolor="white", s=42, zorder=7)
        label = f"#{item['id']}"
        if flight:
            label += " " + item["method"]
        axis.annotate(label, path[0, :Z], xytext=(5, 7), textcoords="offset points",
                      weight="bold", color=color, zorder=8, fontsize=9, clip_on=True)
    for estimate in record["coasts"]:
        axis.scatter(*estimate["center"][:Z], color=RED, marker="X", s=80, zorder=7)
    pairs = visible_match(run["objects"], row) if flight else match(run["objects"], frame, record["observed"])
    axis.text(.975, .955, f"当前匹配  {len(pairs)} / {len(run['objects'])}", color=color,
              transform=axis.transAxes, ha="right", va="center", weight="bold",
              bbox=dict(facecolor="white", edgecolor="none", alpha=.9))


def frames(fig, axes, title, footer, writer):
    """@brief 校验两路目标和扫描后逐帧绘制，跳过预热和无完整未来真值的时刻。
    @param[in,out] fig 复用画布。
    @param[in,out] axes 旧前端与点云前端的俯视图。
    @param[in,out] title 显示当前环境和时刻的文本。
    @param[in,out] footer 显示运动模式的文本。
    @param[in,out] writer 已开启的编码器，空值只生成预览图。
    """
    forest = scans(BAG)
    for name in ENVIRONMENTS:
        old = load(RESULTS / f"{name}_adaptive.json.gz")["runs"]
        new = load(OUTPUT / f"{name}_adaptive.json.gz")["runs"]
        if len(old) != len(new):
            raise ValueError("Mismatched episode count")
        for episode, (before, after) in enumerate(zip(old, new)):
            if before["objects"] != after["objects"]:
                raise ValueError("Mismatched trajectories")
            footer.set_text("       ".join(SHAPE[obj["shape"]] + "  /  " + MOTION[obj["motion"]]
                                            for obj in after["objects"]))
            for frame in range(EVALUATION_FRAMES):
                snapshot = episode == SNAPSHOT_EPISODE and frame == SNAPSHOT_FRAME
                if writer is None and not snapshot:
                    continue
                title.set_text(f"{ENV[name]}     /     场景 {episode + 1:02d}      {frame * SENSOR_STEP_S:.1f} s       ·       同一帧点云，两种前端")
                bg = arena(frame + WARMUP) if name == "arena" else forest[frame % WARMUP]
                points = visible_points(bg, after, frame)
                for axis, run, color in zip(axes, (before, after), (AMBER, GREEN)):
                    draw(axis, run, frame, points, color)
                if snapshot:
                    fig.savefig(OUTPUT / f"{name}.png", dpi=130)
                if writer is not None:
                    writer.grab_frame()


def playback(encode: bool):
    """@brief 每种环境导出固定镜头截图，视频包含全体可评帧，计时按原采样周期。
    @param encode 为真时输出 H.264 视频，只有重建点云和旧新记录一致才完成。
    """
    fig, axes = plt.subplots(1, 2, figsize=(12.8, 8))
    fig.subplots_adjust(left=.06, right=.975, top=.815, bottom=.125, wspace=.11)
    title = fig.text(.068, .93, "", fontsize=19, weight="bold")
    footer = fig.text(.5, .029, "", ha="center", color=MUTED)
    fig.text(.068, .88, "蓝色轮廓   当前实体      黑色虚线   未来 1.2 秒真值      实心点   估计中心      空心点   预测终点      红叉   缺测外推", color=INK)
    for axis, source, color in zip(axes, SOURCES, (AMBER, GREEN)):
        panel(axis, "arena")
        axis.set_title(source, color=color, loc="left", weight="bold")
    writer = FFMpegWriter(fps=round(1 / SENSOR_STEP_S), codec="libx264",
                          extra_args=["-pix_fmt", "yuv420p", "-crf", "20", "-threads", "4", "-movflags", "+faststart"])
    if encode:
        writer.setup(fig, str(OUTPUT / "cloud_comparison.mp4"), dpi=100)
    try:
        frames(fig, axes, title, footer, writer if encode else None)
    finally:
        if encode:
            writer.finish()
        plt.close(fig)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--font", required=True)
    parser.add_argument("--video", action="store_true")
    options = parser.parse_args()
    configure(options.font)
    playback(options.video)
