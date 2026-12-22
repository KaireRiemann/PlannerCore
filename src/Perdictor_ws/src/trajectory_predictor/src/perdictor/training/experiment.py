from copy import deepcopy
from time import perf_counter_ns

from typing import Optional

import torch
from torch import Tensor

from perdictor.core.model import Encoding, Forecast, History, Samples, encode

BATCH = 512
RATE = 0.003
GRAD_LIMIT = 1.0
WARMUP = 30
REPEATS = 300
NS_PER_MS = 1e6
LATENCY_BATCHES = (1, 20)


def predict(model: Forecast, batch: Encoding) -> Tensor:
    """@brief 同一编码送入任一模型，可微分。
    @param model 待训练或评估的预测器。
    @param batch 相同观测时刻定义的批量编码。
    @return 包含全部未来时刻的三维米制位置。
    """
    return model(batch.features, batch.anchor_m, batch.baseline_m)


def distances(model: Forecast, batch: Encoding, future_m: Tensor) -> Tensor:
    """@brief 分批评估，避免验证集规模决定峰值激活内存。
    @param model 当前预测器。
    @param batch 与标签同序的历史编码。
    @param future_m 未来真值（米）。
    @return 每个窗口、每个时刻的欧氏距离（米）。
    """
    errors = []
    for start in range(0, len(future_m), BATCH):
        part = slice(start, start + BATCH)
        forecast = model(batch.features[part], batch.anchor_m[part], batch.baseline_m[part])
        errors.append((forecast - future_m[part]).norm(dim=-1))
    return torch.cat(errors)


def train(mode: str, train_set: Samples, validation: Samples, epochs: int, seed: int,
          residual: Optional[Forecast] = None) -> Forecast:
    """@brief 单进程监督训练，独立运行以固定全局随机种子。
    @param mode 物理基线、直接回归或残差回归。
    @param train_set 训练分区。
    @param validation 仅用于选取最低 ADE 的权重。
    @param epochs 正整数训练轮数。
    @param seed 两种网络使用相同初始化和洗牌。
    @param residual 仅门控训练需要，复制同种子验证集选出的残差骨干，不反向更新。
    @return 带所选轮次记录的模型，训练数值异常时拒绝导出。
    """
    if epochs < 1 or train_set.step_s != validation.step_s:
        raise ValueError("Invalid training schedule")
    torch.manual_seed(seed)
    device = train_set.future_m.device
    model = Forecast(mode).to(device)
    if mode == "cv":
        return model.eval()
    if mode == "adaptive":
        if residual is None or residual.mode != "residual":
            raise ValueError("Adaptive fusion requires a trained residual model")
        model.recurrent = deepcopy(residual.recurrent).requires_grad_(False)
        model.recurrent.flatten_parameters()
        model.head = deepcopy(residual.head).requires_grad_(False)
    optimizer = torch.optim.Adam((param for param in model.parameters() if param.requires_grad), lr=RATE)
    data = encode(train_set.history, train_set.step_s)
    check = encode(validation.history, validation.step_s)
    best = None

    # 保持骨干目标一致；门控阶段只优化残差混合系数。
    for epoch in range(1, epochs + 1):
        model.train()
        for indices in torch.randperm(len(data.features), device=device).split(BATCH):
            forecast = model(data.features[indices], data.anchor_m[indices], data.baseline_m[indices])
            loss = (forecast - train_set.future_m[indices]).norm(dim=-1).mean()
            optimizer.zero_grad(set_to_none=True)
            loss.backward()
            torch.nn.utils.clip_grad_norm_(model.parameters(), GRAD_LIMIT, error_if_nonfinite=True)
            optimizer.step()

        # 保存独立参数副本，不让后续更新修改已经选中的权重。
        model.eval()
        with torch.no_grad():
            score = distances(model, check, validation.future_m).mean().item()
        if best is None or score < best.validation_m:
            best = deepcopy(model)
            best.validation_m = score
            best.epoch = epoch
    return best


def metrics(error_m: Tensor) -> dict:
    """@brief 等权统计各条完整预测，单一预测无事后挑选。
    @param error_m 每个目标窗口在各预测时刻的距离误差（米）。
    @return 样本数、平均误差、末端均值和尾部误差及逐步均值。
    """
    if not len(error_m) or not torch.isfinite(error_m).all():
        raise ValueError("Empty or invalid evaluation")
    final = error_m[:, -1]
    return dict(windows=len(error_m), ade_m=error_m.mean().item(), fde_m=final.mean().item(),
                p95_fde_m=final.quantile(0.95).item(), by_step_m=error_m.mean(0).tolist())


@torch.inference_mode()
def latency(model: Forecast, samples: Samples, size: int) -> dict:
    """@brief 预热后计量主机输入至主机输出的整批耗时，不含 ROS、聚类和调度。
    @param model 只读推理模型。
    @param samples 提供固定输入的独立测试分区。
    @param size 同一批目标数量。
    @return 批次总耗时的中位数及尾部百分位（毫秒）。
    """
    device = samples.future_m.device
    source = samples.to("cpu").history
    history = History(source.points_m[:size], source.times_s[:size], source.seen[:size])
    elapsed_ms = []
    for iteration in range(WARMUP + REPEATS):
        start_ns = perf_counter_ns()
        # 从主机发起，含两端拷贝和同步，与在线消费方式一致。
        inputs = History(history.points_m.to(device), history.times_s.to(device), history.seen.to(device))
        predict(model, encode(inputs, samples.step_s)).cpu()
        if iteration >= WARMUP:
            elapsed_ms.append((perf_counter_ns() - start_ns) / NS_PER_MS)
    values = torch.tensor(elapsed_ms)
    return {f"p{level}_ms": values.quantile(level / 100).item() for level in (50, 95, 99)}
