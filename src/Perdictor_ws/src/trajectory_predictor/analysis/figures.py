"""从评测原始记录与固定权重生成中文对照图。"""
import argparse
import json
from pathlib import Path

import matplotlib
import matplotlib.font_manager as fonts
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap
import numpy as np
import torch

from perdictor.core.model import HORIZON, SENSOR_STEP_S, encode
from perdictor.io.checkpoint import load_model
from perdictor.training.experiment import predict
from perdictor.training.samples import EVAL_COUNT, SCENARIOS, SEED, synthetic

PACKAGE = Path(__file__).resolve().parents[1]
OUT = PACKAGE / "results" / "fusion"
INK = "#182f48"
MUTED = "#51677c"
TEAL = "#008477"
GOLD = "#d58118"
RED = "#b9443c"
BLUE = "#3975bc"
GRID = "#e1e9ef"
MODES = {"cv": "匀速", "direct": "直接回归", "residual": "纯残差",
         "fixed_half": "固定各半", "adaptive": "自适应"}
COLORS = dict(cv=MUTED, direct=BLUE, residual=GOLD, fixed_half="#9156a7", adaptive=TEAL)
LABELS = dict(steady="直行", turn="转弯", brake="制动", accelerate="加速", reverse="反向", stationary="静止")
SEEDS = range(SEED, SEED + 3)
X, Y, Z = range(3)
DEPTH_EXAMPLE_M = 4
# 与 forest_check 中的箱体半宽及半格裕度一致，只用于离线评估。
HALF_M = np.array([.2, .25, .85])
GRID_M = .25
LIMIT_M = HALF_M + GRID_M / 2


def read(name: str) -> dict:
    """@brief 读取以文件名区分的冻结评测结果。
    @param name 不含扩展名的记录名。
    @return JSON 内容，文件不存在时拒绝绘图。
    """
    return json.loads((OUT / (name + ".json")).read_text())


def canvas(title: str, subtitle: str):
    """@brief 设置共享的标题区和图表留白，单进程绘图。
    @param title 中文图标题。
    @param subtitle 数据与统计范围说明。
    @return 调用方负责关闭的画布。
    """
    figure = plt.figure(figsize=(15, 9))
    figure.text(.065, .93, title, fontsize=23, weight="bold")
    figure.text(.065, .887, subtitle, color=MUTED, fontsize=12)
    figure.subplots_adjust(left=.075, right=.96, top=.79, bottom=.105, wspace=.22, hspace=.51)
    return figure


def save(figure, name: str):
    """@brief 保存无界面渲染的图像并释放画布。
    @param figure 由本脚本创建的独占画布。
    @param name 不含后缀的输出名。
    """
    figure.savefig(OUT / (name + ".png"), dpi=130)
    plt.close(figure)


def timeline():
    """@brief 用全量逐帧记录显示目标匹配、缺测、外推和身份变化。"""
    figure = canvas("01    森林横穿   /   每一帧的检测与断轨",
                    "MID-360 仿真背景叠加横穿箱体    ·    每段 13 帧，间隔 0.1 s    ·    格内数字是关联 ID，各版独立编号")
    axes = figure.subplots(2, 1)
    figure.subplots_adjust(top=.80, bottom=.11, hspace=.48, left=.1, right=.90)
    for axis, version, title in zip(axes, ("old", "new"), ("旧版关联 + 纯残差", "运动关联 + 自适应融合")):
        report = read("forest_" + version)
        scenes = sorted(report["scenes"], key=lambda item: item["depth_m"])
        first, *_ = scenes
        axis.set_xlim(-.5, len(first["frames"]) - .5)
        axis.set_ylim(len(scenes) - .5, -.5)
        axis.set_yticks(range(len(scenes)), [f"{scene['depth_m']} m" for scene in scenes])
        axis.set_xticks(range(len(first["frames"])))
        axis.set_title(f"{title}       |       静态段累计候选 {sum(report['static_candidates'])} 个", loc="left")
        axis.grid(False)
        for row, scene in enumerate(scenes):
            draw_row(axis, row, scene["frames"])
    figure.text(.10, .038, "帧序号  0 – 12      ｜      绿色  观测匹配      蓝色  换 ID      橙色  仅外推      浅红  有截断回波但未匹配      灰色  无截断回波      右栏  观测匹配数")
    save(figure, "timeline")


def draw_row(axis, row: int, records: list):
    """@brief 仅对在同一几何门限内的估计着色，计数只使用当前观测。
    @param[in,out] axis 时间轴绘图区。
    @param row 距离所在行。
    @param records 同一段的有序帧。
    """
    previous = None
    matched = 0
    for item in records:
        key = item.get("target_id")
        text = "×" if item["echoes"] else "—"
        color = "#fcddd8" if item["echoes"] else GRID
        if key is not None:
            color = BLUE if previous is not None and key != previous else TEAL
            previous = key
            text = str(key)
            matched += 1
        for coast in item.get("coasts", []):
            if key is None and (np.abs(np.subtract(coast["estimated_m"], item["truth_m"])) <= LIMIT_M).all():
                color = GOLD
                text = str(coast["id"])
        index = item["frame"]
        axis.add_patch(plt.Rectangle((index - .49, row - .47), .98, .94, color=color))
        axis.text(index, row, text, ha="center", va="center", color=INK if color.startswith("#f") or color == GRID else "white")
    axis.text(1.015, row, f"{matched} / {len(records)}", transform=axis.get_yaxis_transform(), va="center")


def diagnostics():
    """@brief 对比相同观测帧的预测距离误差与独立双目标交会试验。"""
    figure = canvas("02    连续跟踪   /   身份恢复与位置偏差",
                    "上排为 4 m 横穿，虚线代表箱体中心真值，点代表当前回波质心    ·    下排分别隔离预测和关联误差")
    horizontal, height, forecast, crossing = figure.subplots(2, 2).flat
    for axis, coordinate, title in ((horizontal, Y, "横向位置 Y"), (height, Z, "高度 Z")):
        track_panel(axis, coordinate)
        axis.set_title(title + "  (m)", loc="left")
        axis.set_xlabel("帧序号")
    horizontal.legend(ncol=2, fontsize=10, loc="upper left")
    height.legend(ncol=2, fontsize=10, loc="upper right")

    # 仅使用所有方案都有匹配且存在未来真值的帧。
    variants = ("old", "cv", "direct", "residual", "new")
    errors = [{(scene["depth_m"], row["frame"]): row["error_m"] for scene in read("forest_" + name)["scenes"]
               for row in scene["frames"] if "error_m" in row} for name in variants]
    common = set.intersection(*map(set, errors))
    values = [np.mean([group[key] for key in common]) for group in errors]
    labels = ["旧版", "新 + 匀速", "新 + 直接", "新 + 残差", "新 + 融合"]
    bars = forecast.bar(labels, values, color=[MUTED, "#8499ac", BLUE, GOLD, TEAL], width=.64)
    forecast.bar_label(bars, fmt="%.3f", padding=3)
    forecast.set_ylim(0, max(values) * 1.23)
    forecast.set_title(f"共同 {len(common)} 帧   /   0.3 s 后平均三维误差  (m)", loc="left")

    # 同一随机流，漏掉交会瞬间时有更大的中心间距，不能推断缺帧本身带来收益。
    for offset, name, label, color in [(-.2, "old", "旧版", MUTED), (.2, "new", "新版", TEAL)]:
        trials = read("crossing_" + name)
        gaps = np.array(list(trials), dtype=int)
        counts = [series.count(0) for series in trials.values()]
        bars = crossing.bar(gaps + offset, counts, width=.38, color=color, label=label)
        crossing.bar_label(bars, padding=2, fontsize=10)
    crossing.set_title("双目标交会   /   全程未换 ID 的试验数（每组 200）", loc="left")
    crossing.set_xticks(gaps, [f"缺 {gap} 帧" for gap in gaps])
    crossing.set_ylim(0, 260)
    crossing.legend(ncol=2, loc="upper left")
    save(figure, "continuity")


def track_panel(axis, coordinate: int):
    """@brief 绘制回波中心、真值和独立外推点，不连线穿过未检出时段。
    @param[in,out] axis 目标绘图区。
    @param coordinate 世界系坐标轴索引。
    """
    for version, title, color in (("old", "旧版", MUTED), ("new", "新版", TEAL)):
        scenes = read("forest_" + version)["scenes"]
        frames = next(scene["frames"] for scene in scenes if scene["depth_m"] == DEPTH_EXAMPLE_M)
        if version == "old":
            axis.plot([row["truth_m"][coordinate] for row in frames], "--", color=INK, label="真值")
        visible = [row for row in frames if "target_id" in row]
        axis.scatter([row["frame"] for row in visible], [row["observed_m"][coordinate] for row in visible],
                     color=color, s=70 if version == "old" else 34, label=title, zorder=3)
        for row in frames:
            for coast in row.get("coasts", []):
                axis.scatter(row["frame"], coast["estimated_m"][coordinate], color=GOLD, marker="D", s=60, label="外推")
    axis.set_xticks(range(len(frames)))
    axis.margins(y=.4)


def matrix(axis, values: np.ndarray, columns: list, title: str):
    """@brief 各格直接标注均值，色深按本表最大值归一化。
    @param[in,out] axis 热图绘图区。
    @param values 运动模式与方案或时间的二维均值表。
    @param columns 列标题。
    @param title 包含统计量纲的标题。
    """
    palette = LinearSegmentedColormap.from_list("green", ["#edf6f7", "#07665d"])
    axis.grid(False)
    axis.imshow(values, cmap=palette, aspect="auto", vmin=0)
    axis.set_xticks(range(len(columns)), columns)
    axis.set_yticks(range(len(SCENARIOS)), list(LABELS.values()))
    axis.set_title(title, loc="left")
    for (row, col), value in np.ndenumerate(values):
        label = f"{value:.3f}" if len(columns) < HORIZON else f"{value:.2f}"
        color = "white" if value > values.max() * .56 else INK
        axis.text(col, row, label, color=color, ha="center", va="center", fontsize=10)


def fusion():
    """@brief 三种随机种子等权统计，按场景显示 ADE 和逐步残差权重。"""
    figure = canvas("03    模式融合   /   哪些时候更依赖物理模型",
                    "三次训练均值    ·    ADE 为全时域平均三维距离    ·    权重为 0 时采用匀速，权重为 1 时采用完整残差")
    scores, gates, simulation, pedestrians = figure.subplots(2, 2).flat
    for axis, dataset, title in ((simulation, "synthetic", "合成测试集"), (pedestrians, "eth", "ETH 留出集")):
        reports = [read(f"{dataset}_{seed}") for seed in SEEDS]
        first, *_ = reports
        times_s = np.arange(1, HORIZON + 1) * first["step_s"]
        for name, label in MODES.items():
            records = [item[name] if name == "fixed_half" else item["models"][name] for item in reports]
            curve = np.mean([item["by_step_m"] for item in records], axis=0)
            axis.plot(times_s, curve, color=COLORS[name], label=f"{label}  {curve.mean():.3f}",
                      linestyle="--" if name in ("direct", "residual") else "-",
                      linewidth=2, marker="." if name == "adaptive" else None)
        axis.set_title(title + "   /   各步均值误差 (m)，图例为 ADE", loc="left")
        axis.set_xlabel("预测时长 (s)")
        axis.legend(loc="upper left", fontsize=10)
        if dataset == "synthetic":
            per_mode = [name for name in MODES if name != "fixed_half"]
            errors = [[np.mean([run["models"][name]["scenarios"][scene]["ade_m"] for run in reports])
                       for name in per_mode] for scene in SCENARIOS]
            weights = [[run["models"]["adaptive"]["scenario_weights"][scene] for scene in SCENARIOS]
                       for run in reports]
            matrix(scores, np.array(errors), [MODES[name] for name in per_mode], "合成集   /   分运动模式 ADE (m)")
            matrix(gates, np.mean(weights, axis=0), [f"{step:.1f}" for step in times_s],
                   "合成集   /   残差平均权重随预测时长 (s) 的变化")
    save(figure, "fusion")


@torch.inference_mode()
def examples():
    """@brief 固定展示每组按自适应三维 ADE 排序的上中位样本，平面图只显示 XY 投影。"""
    dataset = synthetic(SEED + 2, EVAL_COUNT).to("cuda")
    batch = encode(dataset.history, dataset.step_s)
    truth = dataset.future_m
    paths = {"cv": batch.baseline_m}
    for name in ("residual", "adaptive"):
        model = load_model(PACKAGE / "weights" / f"synthetic_{name}.pt", name, SENSOR_STEP_S)
        paths[name] = predict(model.cuda().eval(), batch)
    errors = (paths["adaptive"] - truth).norm(dim=-1).mean(1)
    figure = canvas("04    六种运动   /   历史观测和未来 1.2 秒",
                    "每类 500 条测试轨迹，按自适应三维 ADE 取上中位样本    ·    只画 XY 投影，坐标单位为米，子图独立等比例缩放")
    axes = figure.subplots(2, 3)
    figure.subplots_adjust(top=.76, wspace=.30, hspace=.55)
    groups = torch.arange(len(errors), device=errors.device).chunk(len(SCENARIOS))
    for axis, group, scene in zip(axes.flat, groups, SCENARIOS):
        index = group[errors[group].argsort()[len(group) // 2]]
        history = dataset.history.points_m[index][dataset.history.seen[index]].cpu().numpy()
        axis.plot(history[:, X], history[:, Y], "o:", color=BLUE, markersize=4, label="可见历史")
        future = truth[index].cpu().numpy()
        axis.plot(future[:, X], future[:, Y], color=INK, lw=3.5, marker=".", label="未来真值")
        for name, prediction in paths.items():
            points = prediction[index].cpu().numpy()
            axis.plot(points[:, X], points[:, Y], color=COLORS[name], lw=2.2, label=MODES[name],
                      linestyle="-" if name == "adaptive" else "--", marker="." if name == "adaptive" else None)
        axis.set_title(f"{LABELS[scene]}     /     ADE  {errors[index].item():.3f} m", loc="left")
        axis.set_aspect("equal", adjustable="datalim")
        axis.margins(.15)
    first, *_ = axes.flat
    handles, labels = first.get_legend_handles_labels()
    figure.legend(handles, labels, ncol=len(labels), loc="upper left", bbox_to_anchor=(.06, .876))
    save(figure, "examples")


PREVIEW_FRAMES = {4: (3, 4, 5), 7: (0, 3, 5)}
WARMUP_FRAMES = 10
SLICE_M = .75


def extract(capture: Path):
    """@brief 从完整逐帧观测归档提取绘图用的六帧，保留世界坐标和所有命中格。
    @param capture 对应本次森林回放的 npz 文件，顺序须与报告一致。
    """
    report = read("forest_new")
    cursor = len(report["static_candidates"])
    selected = {}
    with np.load(capture) as source:
        for scene in report["scenes"]:
            cursor += WARMUP_FRAMES
            depth = scene["depth_m"]
            for frame in PREVIEW_FRAMES.get(depth, ()):
                selected[f"{depth}_{frame}"] = source[f"{cursor + frame}_hit"]
            cursor += len(scene["frames"])
        if len(source.files) != 2 * cursor:
            raise ValueError("Unexpected capture length")
    np.savez_compressed(OUT / "returns.npz", **selected)


def clouds():
    """@brief 在各自深度截面显示实际 Mapping 格心，真值框仅用于解释遮挡。"""
    figure = canvas("05    激光回波   /   失联和重新检出",
                    "世界系 Y–Z 截面，距目标深度不超过 0.75 m    ·    灰色为命中格，蓝框为箱体真值，绿色为观测中心，橙色为外推")
    axes = figure.subplots(len(PREVIEW_FRAMES), 3)
    figure.subplots_adjust(top=.78, bottom=.13, wspace=.24, hspace=.52)
    scenes = {scene["depth_m"]: scene["frames"] for scene in read("forest_new")["scenes"]}
    with np.load(OUT / "returns.npz") as hits:
        for panels, (depth, frames) in zip(axes, PREVIEW_FRAMES.items()):
            for axis, frame in zip(panels, frames):
                row = scenes[depth][frame]
                points = hits[f"{depth}_{frame}"]
                visible = points[np.abs(points[:, X] - depth) <= SLICE_M]
                axis.scatter(visible[:, Y], visible[:, Z], marker="s", s=45, color="#9cabb9")
                center = np.asarray(row["truth_m"])
                corner = center - HALF_M
                axis.add_patch(plt.Rectangle((corner[Y], corner[Z]), 2 * HALF_M[Y], 2 * HALF_M[Z],
                                             fill=False, edgecolor=BLUE, linewidth=2))
                status = "未匹配"
                if "observed_m" in row:
                    observed = row["observed_m"]
                    axis.scatter(observed[Y], observed[Z], color=TEAL, s=90, zorder=3)
                    status = f"检出 ID {row['target_id']}"
                for coast in row["coasts"]:
                    estimate = coast["estimated_m"]
                    axis.scatter(estimate[Y], estimate[Z], marker="D", color=GOLD, s=75, zorder=3)
                    status = f"外推 ID {coast['id']}"
                axis.set_title(f"{depth} m   ·   帧 {frame}   ·   {status}   ·   截断 {row['echoes']} 束", loc="left", fontsize=12)
                axis.set(xlim=(-3, 2), ylim=(.5, 3.5), xlabel="Y (m)", ylabel="Z (m)")
                axis.set_aspect("equal")
    figure.text(.075, .035, "截断束数是注入箱体时被截短的原始射线数。多束可能落在同一格，框内也可能投影到其他物体的回波。", color=MUTED)
    save(figure, "returns")


def main():
    """@brief 注册中文字体，在包目录下生成五张可复查的评测图。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("--font", required=True)
    parser.add_argument("--capture", type=Path)
    args = parser.parse_args()
    if args.capture:
        extract(args.capture)
    fonts.fontManager.addfont(args.font)
    family = fonts.FontProperties(fname=args.font).get_name()
    matplotlib.rcParams.update({
        "font.family": family, "font.size": 11, "text.color": INK, "axes.titlepad": 12,
        "axes.edgecolor": "white", "axes.unicode_minus": False, "axes.labelcolor": MUTED,
        "xtick.color": MUTED, "ytick.color": MUTED, "xtick.major.size": 0, "ytick.major.size": 0,
        "axes.grid": True, "grid.color": GRID, "axes.axisbelow": True, "legend.frameon": False,
    })
    timeline()
    diagnostics()
    fusion()
    examples()
    clouds()


if __name__ == "__main__":
    main()
