#!/usr/bin/env python3
"""分别训练、保存、重载，并对同一测试集执行多组单轨迹评测。"""
import argparse
import os
import json
from pathlib import Path

import torch

from perdictor.core.model import MODES, encode
from perdictor.io.checkpoint import load_model, save_model
from perdictor.io.pedestrians import pedestrians
from perdictor.training.experiment import LATENCY_BATCHES, distances, latency, metrics, train
from perdictor.training.samples import EVAL_COUNT, SCENARIOS, SEED, TRAIN_COUNT, synthetic

EPOCHS = 45


def main():
    """@brief 独占训练进程，结果写入明确指定的目录；异常时非零退出。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--eth", type=Path, help="原版 Social GAN datasets.zip")
    parser.add_argument("--epochs", type=int, default=EPOCHS)
    parser.add_argument("--seed", type=int, default=SEED)
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    options = parser.parse_args()
    os.environ.setdefault("CUBLAS_WORKSPACE_CONFIG", ":4096:8")
    device = options.device
    hardware = torch.cuda.get_device_name() if device == "cuda" else "CPU"
    torch.set_num_threads(1)
    torch.use_deterministic_algorithms(True)
    options.output.mkdir(parents=True, exist_ok=True)

    # 分区固定，改变网络种子不改变训练和测试输入。
    if options.eth:
        sets = {key: pedestrians(options.eth, key) for key in ("train", "val", "test")}
        dataset = "eth"
    else:
        sets = dict(train=synthetic(SEED, TRAIN_COUNT), val=synthetic(SEED + 1, EVAL_COUNT),
                    test=synthetic(SEED + 2, EVAL_COUNT))
        dataset = "synthetic"
    if not all(value.isValid() for value in sets.values()):
        raise ValueError("Bad dataset")
    sets = {name: value.to(device) for name, value in sets.items()}
    test = sets["test"]
    data = encode(test.history, test.step_s)
    counts = {name: len(value.future_m) for name, value in sets.items()}
    report = dict(hardware=hardware, device=device, dataset=dataset, seed=options.seed,
                  epochs=options.epochs, counts=counts,
                  step_s=test.step_s, torch=torch.__version__, models={})
    print(dataset, counts, flush=True)

    # 逐个模式执行训练、重载和预测。
    residual = None
    for mode in MODES:
        trained = train(mode, sets["train"], sets["val"], options.epochs, options.seed, residual)
        path = options.output / f"{dataset}_{mode}.pt"
        if mode != "cv":
            save_model(trained, path, test.step_s)
        model = load_model(path, mode, test.step_s).to(device)
        if mode == "residual":
            residual = model
        with torch.inference_mode():
            errors = distances(model, data, test.future_m)
        result = metrics(errors)
        if mode == "adaptive":
            # 同一组物理与残差预测固定各占一半，衡量门控本身的贡献。
            with torch.inference_mode():
                correction = residual(data.features, data.anchor_m, data.baseline_m) - data.baseline_m
                weights = model.mixing(data.features, correction).squeeze(-1)
                half = data.baseline_m + correction / 2
                report["fixed_half"] = metrics((half - test.future_m).norm(dim=-1))
                result["mean_weight"] = weights.mean(0).tolist()
                if not options.eth:
                    groups = weights.chunk(len(SCENARIOS))
                    result["scenario_weights"] = {key: group.mean(0).tolist()
                                                  for key, group in zip(SCENARIOS, groups)}
        result["parameters"] = sum(weight.numel() for weight in model.parameters())
        result["latency"] = {size: latency(model, test, size) for size in LATENCY_BATCHES}
        if device == "cuda":
            # 用相同的 GPU 训练权重，在本机对照 CPU 路径。
            cpu_model = load_model(path, mode, test.step_s)
            cpu_set = test.to("cpu")
            result["cpu_latency"] = {size: latency(cpu_model, cpu_set, size) for size in LATENCY_BATCHES}
        if mode != "cv":
            result.update(epoch=trained.epoch, validation_ade_m=trained.validation_m)
        if not options.eth:
            parts = errors.chunk(len(SCENARIOS))
            result["scenarios"] = {name: metrics(part) for name, part in zip(SCENARIOS, parts)}
        report["models"][mode] = result
        print(mode, result["ade_m"], result["fde_m"], flush=True)

    output = options.output / f"{dataset}.json"
    output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf8")


if __name__ == "__main__":
    main()
