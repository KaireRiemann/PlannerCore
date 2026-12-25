"""独立监督几何中心误差和点簇归属，筛选策略不反向改变跟踪器或轨迹模型。"""
import argparse
import copy
import json
from pathlib import Path

import torch
from torch.nn import functional

from train_quality import (
    BATCH_SIZE, CLIP, DEVICE, EPOCHS, RATE, ROOT, TRAIN_SEED, VALID_SEED, SEED,
    Dataset, augment, read, support_bin,
)
from perdictor.core.quality import CenterNet, VERSION

NEGATIVE_COST = 45.
REJECT_BUDGET = .006
SPARSE_LIMIT = .03


def optimize(model: CenterNet, data: Dataset, optimizer):
    """@brief 正例监督中心相对偏移，所有候选监督点簇是否来自真实目标。
    @param[in,out] model GPU 上的当前中心校正器。
    @param data 独立的训练集，所有标签均离线生成。
    @param[in,out] optimizer 当前网络的优化器。
    """
    for indices in torch.randperm(len(data.valid), device=DEVICE).split(BATCH_SIZE):
        batch, target = augment(data.features[indices], data.offset_m[indices, None])
        positive = data.foreground[indices].float()
        correction, logits = model(batch)
        errors = (target.squeeze(1) - correction).norm(dim=1)
        regression = (positive * errors).sum() / positive.sum().clamp_min(1)
        weights = positive + NEGATIVE_COST * (1 - positive)
        classification = functional.binary_cross_entropy_with_logits(logits, positive, weight=weights)

        optimizer.zero_grad(set_to_none=True)
        (regression + classification).backward()
        torch.nn.utils.clip_grad_norm_(model.parameters(), CLIP)
        optimizer.step()


def train(root: Path):
    """@brief 仅按验证正例定位误差选模型并按验证集约束拒绝率。
    @param root 包含逐点首交归属标签的独立训练与验证文件夹。
    """
    torch.manual_seed(SEED)
    data = read(root, TRAIN_SEED)
    valid = read(root, VALID_SEED)
    model = CenterNet().to(DEVICE)
    optimizer = torch.optim.AdamW(model.parameters(), lr=RATE)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, EPOCHS)
    losses = []
    best = None
    for epoch in range(EPOCHS):
        optimize(model, data, optimizer)
        scheduler.step()
        with torch.no_grad():
            shift, _ = model(valid.features)
            score = float((shift - valid.offset_m).norm(dim=1)[valid.foreground].mean())
            if not losses or score < min(losses):
                best = copy.deepcopy(model)
            losses.append(score)
            print(epoch, score, flush=True)

    # 保护稀疏正确测量，允许的验证拒绝率对整体和稀疏子集分别设上界。
    best.recurrent.flatten_parameters()
    with torch.no_grad():
        _, logits = best(valid.features)
        sparse = valid.valid & (support_bin(valid.features) == 0)
        threshold = torch.minimum(torch.quantile(logits[valid.valid], REJECT_BUDGET),
                                  torch.quantile(logits[sparse], SPARSE_LIMIT))
        best.threshold.copy_(threshold)
    torch.save(dict(version=VERSION, model=best.state_dict()), ROOT / "weights/center.pt")
    stats = dict(validation_m=losses, threshold=float(threshold), foreground=int(data.foreground.sum()),
                 parameters=sum(item.numel() for item in best.parameters()))
    (ROOT / "results/quality/center.json").write_text(json.dumps(stats, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    train(parser.parse_args().root)
