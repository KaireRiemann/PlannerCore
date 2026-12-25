"""用独立障碍物轨迹训练运动补偿后的候选点判别器。"""
import argparse
import json
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional

from train_patch import (
    AUGMENT_PERIOD, BATCH, DEVICE, LEARNING_RATE, NOISE_STD_M, RADIUS_M, ROOT, STEP_NS,
    View, background, jitter,
)
from perdictor.frontend.accumulation import Accumulator, SparseNet, VERSION
from perdictor.frontend.temporal import encode_patch
from perdictor.frontend.visibility import DepthRing, Visibility
from perdictor.io.checkpoint import load_patch
from perdictor.simulation.flight import beside_route
from perdictor.simulation.rays import render
from perdictor.simulation.scene import BALANCED_RUNS, LENGTH, WARMUP, generate

TRAIN = 51223
VALID = 51224
FOREST_RUNS = 3 * BALANCED_RUNS
ROOM_RUNS = 4
VALID_RUNS = 6
NEGATIVE_RATE = .22
EPOCHS = 20


def samples(seed: int, forest: list, episodes: int):
    """@brief 仅冻结的前端和历史扫描生成特征，首交标签只用于训练损失。
    @param seed 训练或验证场景种子。
    @param forest 静态背景，空列表表示开阔环境。
    @param episodes 独立轨迹数量。
    @return GPU 上的候选输入和同序布尔标签。
    """
    patch = load_patch(ROOT / "weights/temporal_patch.pt").to(DEVICE)
    generator = np.random.default_rng(seed)
    history = DepthRing(Visibility(), DEVICE)
    inputs = []
    targets = []
    for episode in range(episodes):
        history.clear()
        accumulated = Accumulator(DEVICE, RADIUS_M)
        objects = generate(seed, episode)
        if forest:
            objects = beside_route(objects)
        noise_m = generator.uniform(0., NOISE_STD_M) if episode % 2 else 0.
        scale = (episode % AUGMENT_PERIOD) / (AUGMENT_PERIOD - 1)
        for index in range(WARMUP + LENGTH):
            view = background(index, forest)
            frame = index - WARMUP
            scan = render(view.points_m, objects if frame >= 0 else [], frame, view.origin_m)
            points = scan.points_m + generator.normal(scale=noise_m, size=scan.points_m.shape)
            registered = jitter(view, points, scale, generator)
            stamp_ns = (index + 1) * STEP_NS
            cloud = registered.points_m.astype("f")
            features = encode_patch(history, stamp_ns, cloud, registered.origin_m)

            # 在线预热期间不建立候选轨迹，原始扫描仍提供静态上下文。
            with torch.no_grad():
                scores = patch(features).sigmoid() if frame >= 0 else features.new_zeros(len(cloud))
                rows, encoded = accumulated.encode(stamp_ns, scores.new_tensor(cloud),
                                                   scores.new_tensor(registered.origin_m), scores)
            if frame < 0:
                continue
            hits = np.linalg.norm(scan.points_m - view.points_m, axis=1) > np.finfo(np.float32).eps
            labels = torch.as_tensor(hits, device=DEVICE)[rows]
            keep = torch.ones_like(labels)
            if seed == TRAIN:
                keep = labels | (torch.rand(len(labels), device=DEVICE) < NEGATIVE_RATE)
            inputs.append(encoded[keep])
            targets.append(labels[keep])
        print(seed, episode, flush=True)
    return torch.cat(inputs), torch.cat(targets)


def train(path: Path):
    """@brief 用独立验证集的逐点交叉熵选择参数，并输出训练记录。
    @param path 静态森林飞行背景归档，只读。
    """
    torch.manual_seed(TRAIN)
    with np.load(path) as data:
        views = [View(origin, 0., data[str(index)]) for index, origin in enumerate(data["origins"])]
    groups = [samples(TRAIN, views, FOREST_RUNS), samples(TRAIN, [], ROOM_RUNS)]
    inputs = torch.cat([points for points, _ in groups])
    targets = torch.cat([labels for _, labels in groups]).float()
    validation, truth = samples(VALID, views, VALID_RUNS)
    model = SparseNet().to(DEVICE)
    optimizer = torch.optim.AdamW(model.parameters(), lr=LEARNING_RATE)

    # 负例抽样修正先验，保持在线分数独立于训练采样率。
    bias = np.log(NEGATIVE_RATE)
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
            print(epoch, score, flush=True)
            if score < best:
                best = score
                torch.save(dict(version=VERSION, model=model.state_dict(), epoch=epoch),
                           ROOT / "weights/sparse.pt")
    stats = dict(train=TRAIN, validation=VALID, total=len(inputs), positive=int(targets.sum()),
                 valid_count=len(truth), valid_positive=int(truth.sum()), validation_bce=losses)
    (ROOT / "results/sparse/training.json").write_text(json.dumps(stats, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("archive", type=Path)
    train(parser.parse_args().archive)
