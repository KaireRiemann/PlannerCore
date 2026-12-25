"""按完整场次拆分训练、模型选择与逐时域独立校准。"""
import argparse
import copy
from dataclasses import dataclass
import json
from pathlib import Path

import numpy as np
import torch
from torch.nn import functional

from quality_data import (
    ARENA_CYCLES, BALANCED_RUNS, CALIBRATION_SEED, DEVICE, FOREST_CYCLES, ROOT, TRAIN_SEED, VALID_SEED,
)
from perdictor.core import evidence as feature
from perdictor.core.model import HORIZON, HISTORY, XYZ
from perdictor.core.quality import QualityNet, QUANTILE, VERSION, BINS, support_bin

BATCH_SIZE = 384
EPOCHS = 75
RATE = .003
NEGATIVE_COST = 18.
REJECTION_BUDGET = .013
SPARSE_BUDGET = .05
SEED = 13429
CLIP = 2.
VECTORS = (feature.POSITION, feature.OFFSET, feature.VELOCITY, feature.IMM_SPEED, feature.RAY)
SCALES = (feature.EXTENT, feature.POSITION_STD, feature.VELOCITY_STD)


@dataclass(frozen=True)
class Dataset:
    features: torch.Tensor
    valid: torch.Tensor
    future_m: torch.Tensor
    foreground: torch.Tensor
    offset_m: torch.Tensor

    def isValid(self) -> bool:
        """@brief 校验当前锚点和正负例标签，负例不参与轨迹拟合。
        @return 形状一致、标签齐备且数值有限时为真。
        """
        return (self.features.shape == (len(self.valid), HISTORY, feature.WIDTH)
                and self.future_m.shape == (len(self.valid), HORIZON, XYZ)
                and self.foreground.shape == self.valid.shape and self.foreground.dtype == torch.bool
                and self.offset_m.shape == (len(self.valid), XYZ) and torch.isfinite(self.offset_m).all()
                and self.valid.dtype == torch.bool and bool(self.valid.any())
                and torch.isfinite(self.features).all() and torch.isfinite(self.future_m).all())


def read(root: Path, seed: int) -> Dataset:
    """@brief 按预定文件清单读取完整分区，缺失任何场次均拒绝训练。
    @param root 实测检测轨迹归档目录。
    @param seed 当前分区种子。
    @return 已校验的 GPU 张量组。
    """
    columns = dict(features=[], valid=[], future_m=[], foreground=[], offset_m=[])
    for env, cycles in (("forest", FOREST_CYCLES), ("arena", ARENA_CYCLES)):
        count = BALANCED_RUNS * cycles if seed == TRAIN_SEED else BALANCED_RUNS
        for index in range(count):
            with np.load(root / f"{seed}-{env}-{index}.npz") as sample:
                for name, values in columns.items():
                    values.append(sample[name])
    dataset = Dataset(**{key: torch.as_tensor(np.concatenate(value), device=DEVICE) for key, value in columns.items()})
    if not dataset.isValid():
        raise ValueError("Malformed training archive")
    return dataset


def augment(batch: torch.Tensor, future: torch.Tensor):
    """@brief 同步随机交换和镜像水平轴，尺寸和标准差只交换不变号。
    @param batch 单批质量历史。
    @param future 对应相对位移，米。
    @return 在同一新坐标系下的特征和未来位移。
    """
    size = len(batch)
    horizontal = torch.randint(2, (size,), device=DEVICE)
    vertical = torch.full_like(horizontal, XYZ - 1)
    order = torch.stack((horizontal, 1 - horizontal, vertical), dim=1)[:, None]
    signs = torch.randint(2, (size, 1, XYZ), device=DEVICE) * 2 - 1
    signs[..., XYZ - 1] = 1
    transformed = batch.clone()
    for block in VECTORS:
        transformed[..., block] = batch[..., block].gather(-1, order.expand(-1, HISTORY, -1)) * signs
    for block in SCALES:
        transformed[..., block] = batch[..., block].gather(-1, order.expand(-1, HISTORY, -1))
    return transformed, future.gather(-1, order.expand(-1, future.shape[1], -1)) * signs


def optimize(network: QualityNet, dataset: Dataset, optimizer):
    """@brief 单轮训练，轨迹和分位损失只对当前匹配成功的样本计算。
    @param[in,out] network CUDA 预测器。
    @param dataset 本轮训练场次。
    @param[in,out] optimizer 持有网络参数的优化器。
    """
    for indices in torch.randperm(len(dataset.valid), device=DEVICE).split(BATCH_SIZE):
        batch, target = augment(dataset.features[indices], dataset.future_m[indices])
        valid = dataset.valid[indices].float()
        pred = network(batch)
        error = (target - pred.displacement_m).norm(dim=-1)
        delta = error.detach() - pred.radius_m
        quantile_loss = torch.maximum(QUANTILE * delta, (QUANTILE - 1) * delta)
        weights = valid + NEGATIVE_COST * (1 - valid)
        classification = functional.binary_cross_entropy_with_logits(pred.logit, valid, weight=weights)
        regression = ((error + quantile_loss) * valid[:, None]).sum() / (HORIZON * valid.sum().clamp_min(1))

        optimizer.zero_grad(set_to_none=True)
        (regression + classification).backward()
        torch.nn.utils.clip_grad_norm_(network.parameters(), CLIP)
        optimizer.step()


@torch.no_grad()
def calibrate(network: QualityNet, valid: Dataset, calibration: Dataset) -> dict:
    """@brief 验证集限制正确观测的拒绝比例，再以独立分区逐步校准半径。
    @param[in,out] network 已按验证误差选择的参数。
    @param valid 验证集，确定可靠度门限。
    @param calibration 只用于分位数校准的独立轨迹。
    @return 门限、分组样本数和验证集的误报保留计数。
    """
    scores = network(valid.features).logit
    sparse = valid.valid & (support_bin(valid.features) == 0)
    threshold = torch.minimum(torch.quantile(scores[valid.valid], REJECTION_BUDGET),
                              torch.quantile(scores[sparse], SPARSE_BUDGET))
    network.threshold.copy_(threshold)

    # 两种发布策略分别校准，用实际入簇点数分层。校准集不再参与权重或门限选择。
    pred = network(calibration.features)
    ratio = (pred.displacement_m - calibration.future_m).norm(dim=-1) / pred.radius_m
    counts = []
    for screen in (False, True):
        keep = calibration.valid & (pred.logit >= threshold) if screen else calibration.valid
        for group in range(BINS):
            group_scores = ratio[keep & (support_bin(calibration.features) == group)]
            if not len(group_scores):
                raise ValueError("Empty calibration stratum")
            scale = torch.quantile(group_scores, QUANTILE, dim=0, interpolation="higher")
            network.scale[int(screen), group].copy_(scale)
            counts.append(len(group_scores))
    return dict(threshold_logit=float(threshold), groups=counts, valid_fp=int((~valid.valid).sum()),
                retained_fp=int(((scores >= threshold) & ~valid.valid).sum()))


def train(root: Path):
    """@brief 固定种子在 GPU 上训练，归档验证最优模型及校准数据摘要。
    @param root 已生成的独立场次目录。
    """
    torch.manual_seed(SEED)
    data = read(root, TRAIN_SEED)
    valid = read(root, VALID_SEED)
    calibration = read(root, CALIBRATION_SEED)
    model = QualityNet().to(DEVICE)
    optimizer = torch.optim.AdamW(model.parameters(), lr=RATE)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, EPOCHS)
    losses = []
    best = None
    for epoch in range(EPOCHS):
        optimize(model, data, optimizer)
        scheduler.step()
        with torch.no_grad():
            pred = model(valid.features)
            score = float((pred.displacement_m - valid.future_m).norm(dim=-1)[valid.valid].mean())
            if not losses or score < min(losses):
                best = copy.deepcopy(model)
            losses.append(score)
            print(epoch, score, flush=True)

    # 固定模型之后再校准，部署无需读取样本或仿真器。
    best.recurrent.flatten_parameters()
    stats = calibrate(best, valid, calibration)
    stats.update(validation_ade_m=losses, epoch=int(np.argmin(losses)), seed=TRAIN_SEED,
                 validation=VALID_SEED, calibration=CALIBRATION_SEED, training=len(data.valid),
                 positives=int(data.valid.sum()), parameters=sum(item.numel() for item in best.parameters()))
    torch.save(dict(version=VERSION, model=best.state_dict()), ROOT / "weights/quality.pt")
    (ROOT / "results/quality/training.json").write_text(json.dumps(stats, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    train(parser.parse_args().root)
