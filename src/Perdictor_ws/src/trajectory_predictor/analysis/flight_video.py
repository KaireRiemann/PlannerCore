"""移动视点两路逐帧回放，离线只用真值重建可视化，不重新预测。"""
import argparse
import zlib

import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
import numpy as np

from cloud_video import bodies, draw
from scene_metrics import ENVIRONMENTS, load
from scene_view import AMBER, BAG, DISPLAY_HALF_M, ENV, GREEN, MUTED, RESULTS, SHAPE, configure
from perdictor.io.scene import flight_scans
from perdictor.simulation.evaluation import visible_match
from perdictor.simulation.flight import FOREST_CYCLE
from perdictor.simulation.rays import arena, render
from perdictor.simulation.scene import EVALUATION_FRAMES, SENSOR_STEP_S, WARMUP, Z

OUTPUT = RESULTS.parent / "flight"
PREVIEW_EPISODE = 2
PREVIEW_FRAME = 38
SPARSE_EPISODE = 2
SPARSE_FRAME = 57
RETURN_EPISODE = 7
RETURN_FRAME = 54
LIMITS = {"arena": ((-2., 7.), (-4.5, 4.5)), "forest": ((-2., 7.), (-7., 2.))}


def reconstruct(background: list, run: dict, frame: int) -> np.ndarray:
    """@brief 重建同一视点的实际扫描并校验传输字节。
    @param background 森林预热与飞行周期，室内为空。
    @param run 单场 ROS 真值和完整记录。
    @param frame 动态时刻帧号。
    @return 同刻光心附近高度带内的世界系回波（米），不一致则中止。
    """
    index = frame + WARMUP
    row = run["frames"][index]
    sensor = np.asarray(row["origin_m"])
    if background:
        points = background[WARMUP + frame % FOREST_CYCLE].points_m
    else:
        points = arena(index, sensor, row["yaw_rad"])
    scan = render(points, bodies(run), frame, sensor)
    if zlib.crc32(scan.points_m.astype("<f4").tobytes()) != row["cloud_crc32"]:
        raise ValueError("Unexpected point cloud")
    return scan.points_m[np.abs(scan.points_m[:, Z] - sensor[Z]) < DISPLAY_HALF_M]


def playback(encode: bool, recovery: bool = False, sparse: bool = False, quality: bool = False):
    """@brief 并排导出两路同帧检测、缺测和预测，覆盖所有可评估帧。
    @param encode 真时生成十赫兹无声视频，假时仅输出预览图。
    @param recovery 启用移动前端与时序重捕获的对照。
    @param sparse 启用稀疏目标方案对照，底部标出两路各自的匹配 ID。
    @param quality 展示发布筛选、中心校正与预测半径。
    """
    folder = OUTPUT.parent / "recovery" if recovery else OUTPUT
    methods = ("previous", "full") if recovery else ("mapping", "mobile")
    titles = ("原移动前端", "时序分类与遮挡重捕获") if recovery else ("建图观测", "移动视点前端")
    if sparse:
        folder = OUTPUT.parent / "sparse"
        methods = ("baseline", "full")
        titles = ("上版时序分类与遮挡恢复", "运动补偿累积 + IMM + 几何重关联")
    if quality:
        folder = OUTPUT.parent / "quality"
        methods = ("baseline", "full")
        titles = ("稀疏前端 + 原自适应预测", "质量筛选 + 中心校正 + 物理残差预测")
    fig, axes = plt.subplots(1, 2, figsize=(12.8, 8))
    fig.subplots_adjust(left=.055, right=.975, top=.81, bottom=.135, wspace=.1)
    title = fig.text(.065, .925, "", fontsize=19, weight="bold")
    footer = fig.text(.5, .032, "", ha="center", color=MUTED)
    if quality:
        fig.text(.065, .87, "红三角  无人机        蓝色  真值        虚线  未来 1.2 s        彩线  预测        红叉  外推        绿圆  末步 90% 误差半径投影")
    else:
        fig.text(.065, .87, "红三角  无人机与航迹        蓝色  障碍物真值        黑虚线  未来 1.2 s 真值        彩线  预测        红叉  缺测外推")
    for axis, label, color in zip(axes, titles, (AMBER, GREEN)):
        axis.set_aspect("equal")
        axis.set(xlabel="X  (m)", ylabel="Y  (m)")
        axis.set_title(label if quality else label + "   /   自适应预测", color=color, loc="left", weight="bold")

    # 仅对画布编码，预测和目标身份全部来自原始记录。
    writer = FFMpegWriter(fps=round(1 / SENSOR_STEP_S), codec="libx264",
                          extra_args=["-pix_fmt", "yuv420p", "-crf", "20", "-threads", "4", "-movflags", "+faststart"])
    if encode:
        writer.setup(fig, str(folder / "flight.mp4"), dpi=100)
    try:
        for env in ENVIRONMENTS:
            for axis in axes:
                axis.set(xlim=LIMITS[env][0], ylim=LIMITS[env][1])
            background = flight_scans(BAG) if env == "forest" else []
            baseline, mobile = [load(folder / f"{env}_{method}.json.gz")["runs"] for method in methods]
            if len(baseline) != len(mobile):
                raise ValueError("Episode count mismatch")
            for episode, run in enumerate(mobile):
                draw_episode(episode, env, background, run, baseline[episode], axes, title, footer,
                             writer if encode else None, folder, recovery, sparse, quality)
    finally:
        if encode:
            writer.finish()
        plt.close(fig)


def identity_caption(reference: dict, run: dict, frame: int) -> str:
    """@brief 逐目标显示实测匹配，空缺和外推均用横线，ID 仅可在同一侧跨帧比较。
    @param reference 基线同场记录。
    @param run 完整方案同场记录。
    @param frame 从零起计的动态帧号。
    @return 同一真值顺序的回波数和两路独立 ID。
    """
    row = run["frames"][frame + WARMUP]
    measurements = [visible_match(data["objects"], data["frames"][frame + WARMUP]) for data in (reference, run)]
    labels = []
    for body in run["objects"]:
        key = body["id"]
        ids = [f"#{match[key]['id']}" if key in match else "—" for match in measurements]
        labels.append(f"{SHAPE[body['shape']]}  {row['echoes'][str(key)]} 束   " + " / ".join(ids))
    return "实测 ID（左 / 右）     " + "          ".join(labels)


def draw_episode(episode, env, background, run, reference, axes, title, footer, writer, folder, recovery, sparse, quality):
    """@brief 对同一段飞行同步绘制建图及移动前端的观测结果。
    @param episode 从零开始的独立轨迹序号。
    @param env 环境名称。
    @param background 静态背景的对应扫描。
    @param run 移动前端实验记录。
    @param reference 建图实验记录。
    @param[in,out] axes 复用的双面板世界系俯视图。
    @param[in,out] title 画面标题。
    @param[in,out] footer 各实体截获回波数。
    @param[in,out] writer 已开启的视频流，为空时只导出预览。
    @param folder 当前对照的图像输出目录。
    @param recovery 选择重捕获对照的固定预览帧。
    @param sparse 显示稀疏实测及身份对照。
    @param quality 叠加预测末步三维误差球在水平面的投影。
    """
    if reference["objects"] != run["objects"]:
        raise ValueError("Mismatched truth")
    for frame in range(EVALUATION_FRAMES):
        preview = episode == PREVIEW_EPISODE and frame == PREVIEW_FRAME
        if recovery and env == "forest":
            preview = episode == RETURN_EPISODE and frame == RETURN_FRAME
        if (sparse or quality) and env == "forest":
            preview = episode == SPARSE_EPISODE and frame == SPARSE_FRAME
        if writer is None and not preview:
            continue
        row = run["frames"][frame + WARMUP]
        if row["cloud_crc32"] != reference["frames"][frame + WARMUP]["cloud_crc32"]:
            raise ValueError("Mismatched scan")

        title.set_text(f"{ENV[env]}     /     移动雷达与随机障碍物       ·       第 {episode + 1:02d} 场      {frame * SENSOR_STEP_S:.1f} s")
        caption = "       ".join(f"{SHAPE[obj['shape']]}  {row['echoes'][str(obj['id'])]} 束" for obj in run["objects"])
        footer.set_text("当帧回波      " + caption + "          /          灰点仅显示雷达上下 1.3 m")
        if sparse or quality:
            footer.set_text(identity_caption(reference, run, frame))
        cloud = reconstruct(background, run, frame)
        for axis, data, color in zip(axes, (reference, run), (AMBER, GREEN)):
            draw(axis, data, frame, cloud, color, flight=True)
        if quality:
            for item in row["mapping"]["observed"]:
                region = plt.Circle(item["future"][-1][:Z], item["radius90_m"][-1],
                                    color=GREEN, alpha=.17, zorder=2)
                axes[-1].add_patch(region)
        if preview:
            title.figure.savefig(folder / f"{env}.png", dpi=125)
        if writer is not None:
            writer.grab_frame()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--font", required=True)
    parser.add_argument("--video", action="store_true")
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--recovery", action="store_true")
    group.add_argument("--sparse", action="store_true")
    group.add_argument("--quality", action="store_true")
    options = parser.parse_args()
    configure(options.font)
    playback(options.video, options.recovery, options.sparse, options.quality)
