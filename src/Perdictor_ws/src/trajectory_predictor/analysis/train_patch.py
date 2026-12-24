"""仅用训练种子做局部时序分类，监督来自激光束首交，不读取测试记录。"""
import argparse
from pathlib import Path
import json

import numpy as np
import torch
from torch.nn import functional

from perdictor.core.tracking import NS_PER_S
from perdictor.frontend.temporal import PatchNet, VERSION, encode_patch
from perdictor.frontend.visibility import DepthRing, Visibility
from perdictor.simulation.flight import FOREST_CYCLE, View, airborne, beside_route
from perdictor.simulation.rays import arena, render
from perdictor.simulation.scene import BALANCED_RUNS, LENGTH, SENSOR_STEP_S, WARMUP, generate

TRAIN_SEED = 41607
VALID_SEED = 41608
ROOM_RUNS = 6
NEGATIVE_FRACTION = .10
NOISE_STD_M = .012
TRAIN_CYCLES = 3
POSE_STD_M = .04
YAW_STD_RAD = np.deg2rad(.6)
AUGMENT_PERIOD = 4
VALID_RUNS = 4
EPOCHS = 22
BATCH = 4096
LEARNING_RATE = .003
RADIUS_M = 10.
STEP_NS = round(SENSOR_STEP_S * NS_PER_S)
DEVICE = "cuda"
ROOT = Path(__file__).resolve().parents[1]


def prepare(path: Path):
    """@brief 系统 Python 提取静态森林的飞行背景。
    @param path 训练用背景归档输出路径。
    """
    from perdictor.io.scene import flight_scans
    from scene_view import BAG

    views = flight_scans(BAG)
    np.savez(path, origins=[view.origin_m for view in views],
             **{str(index): view.points_m for index, view in enumerate(views)})


def background(index: int, forest: list) -> View:
    """@brief 按同一时钟返回背景扫描，训练器不使用测试轨迹。
    @param index 含预热的场次帧号。
    @param forest 闭合飞行周期，空时使用室内场。
    @return 同刻雷达光心和世界系背景点（米）。
    """
    if forest:
        slot = index if index < WARMUP else WARMUP + (index - WARMUP) % FOREST_CYCLE
        return forest[slot]
    view = airborne(index)
    return View(view.origin_m, view.yaw_rad, arena(index, view.origin_m, view.yaw_rad))


def jitter(view: View, scan_m: np.ndarray, scale: float, rng: np.random.Generator) -> View:
    """@brief 为整帧点云和光心施加一致的配准扰动，保留原始激光束标签。
    @param view 当前仿真雷达的真值位姿。
    @param scan_m 有目标的世界系回波（米）。
    @param scale 平移和偏航噪声标准差的比例。
    @param[in,out] rng 独立训练随机流。
    @return 带每帧里程计误差的世界系回波与光心。
    """
    yaw = rng.normal(scale=scale * YAW_STD_RAD)
    cosine, sine = np.cos(yaw), np.sin(yaw)
    rotation = np.array([[cosine, -sine, 0.], [sine, cosine, 0.], [0., 0., 1.]])
    origin = view.origin_m + rng.normal(scale=scale * POSE_STD_M, size=view.origin_m.shape)
    points = (scan_m - view.origin_m) @ rotation.T + origin
    return View(origin, view.yaw_rad + yaw, points)


def samples(seed: int, forest: list, episodes: int):
    """@brief 从独立随机运动生成监督，预热只提供历史，不向分类器暴露真值。
    @param seed 训练或验证种子。
    @param forest 对齐后的飞行背景，可为空。
    @param episodes 场数。
    @return CUDA 上的特征和布尔标签，训练负例随机抽样。
    """
    generator = np.random.default_rng(seed)
    history = DepthRing(Visibility(), DEVICE)
    features = []
    labels = []
    for episode in range(episodes):
        history.clear()
        objects = generate(seed, episode)
        if forest:
            objects = beside_route(objects)
        noise_m = generator.uniform(0., NOISE_STD_M) if episode % 2 else 0.
        scale = (episode % AUGMENT_PERIOD) / (AUGMENT_PERIOD - 1)
        for index in range(WARMUP + LENGTH):
            view = background(index, forest)
            frame = index - WARMUP
            scan = render(view.points_m, objects if frame >= 0 else [], frame, view.origin_m)
            hits = np.linalg.norm(scan.points_m - view.points_m, axis=1) > np.finfo(np.float32).eps
            points = scan.points_m + generator.normal(scale=noise_m, size=scan.points_m.shape)
            perturbed = jitter(view, points, scale, generator)
            encoded = encode_patch(history, (index + 1) * STEP_NS,
                                   perturbed.points_m.astype("f"), perturbed.origin_m)
            if frame < 0:
                continue

            # 先计算完整邻域再采样，避免监督掩码改变几何或时间上下文。
            keep = np.linalg.norm(points - view.origin_m, axis=1) <= RADIUS_M
            if seed == TRAIN_SEED:
                keep &= hits | (generator.random(len(hits)) < NEGATIVE_FRACTION)
            features.append(encoded[torch.as_tensor(keep, device=DEVICE)])
            labels.append(torch.as_tensor(hits[keep], device=DEVICE))
    return torch.cat(features), torch.cat(labels)


def train(path: Path):
    """@brief 以完整验证帧的二分类交叉熵选择参数，保存可移植权重。
    @param path 静态森林背景文件。
    """
    torch.manual_seed(TRAIN_SEED)
    with np.load(path) as data:
        views = [View(origin, 0., data[str(index)]) for index, origin in enumerate(data["origins"])]
    train_sets = [samples(TRAIN_SEED, views, TRAIN_CYCLES * BALANCED_RUNS), samples(TRAIN_SEED, [], ROOM_RUNS)]
    inputs = torch.cat([points for points, _ in train_sets])
    targets = torch.cat([label for _, label in train_sets]).float()
    validation, truth = samples(VALID_SEED, views, VALID_RUNS)
    model = PatchNet().to(DEVICE)
    optimizer = torch.optim.AdamW(model.parameters(), lr=LEARNING_RATE)

    # 负例抽样校正，部署端读取原始 logits 的 sigmoid。
    bias = np.log(NEGATIVE_FRACTION)
    best = float("inf")
    losses = []
    for epoch in range(EPOCHS):
        for indices in torch.randperm(len(inputs), device=DEVICE).split(BATCH):
            logits = model(inputs[indices]) - bias
            loss = functional.binary_cross_entropy_with_logits(logits, targets[indices])
            optimizer.zero_grad(set_to_none=True)
            loss.backward()
            optimizer.step()
        with torch.no_grad():
            logits = torch.cat([model(section) for section in validation.split(BATCH)])
            score = functional.binary_cross_entropy_with_logits(logits, truth.float()).item()
            losses.append(score)
            print(epoch, score, int(((logits > 0) & truth).sum()), int(((logits > 0) & ~truth).sum()), flush=True)
            if score < best:
                best = score
                torch.save(dict(version=VERSION, model=model.state_dict(), epoch=epoch),
                           ROOT / "weights/temporal_patch.pt")
    stats = dict(train=TRAIN_SEED, validation=VALID_SEED, total=len(inputs), positive=int(targets.sum()),
                 valid_count=len(truth), valid_positive=int(truth.sum()), validation_bce=losses)
    (ROOT / "results/recovery/training.json").write_text(json.dumps(stats, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("archive", type=Path)
    parser.add_argument("--prepare", action="store_true")
    args = parser.parse_args()
    if args.prepare:
        prepare(args.archive)
    else:
        train(args.archive)
