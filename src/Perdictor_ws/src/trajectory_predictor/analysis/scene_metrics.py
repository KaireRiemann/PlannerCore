"""核对多模式 ROS 输入和逐帧观测，输出共同统计口径的报告。"""
import argparse
import gzip
import json
from pathlib import Path

from perdictor.core.model import MODES
from perdictor.simulation.evaluation import evaluate

ENVIRONMENTS = ("arena", "forest")


def load(path: Path) -> dict:
    """@brief 读取一次完整的双节点实验。
    @param path 压缩 ROS 记录路径。
    @return 完整场景和设置，截断时抛异常。
    """
    with gzip.open(path, "rt", encoding="utf8") as stream:
        return json.load(stream)


def inputs(runs: list) -> list:
    """@brief 提取不依赖预测值的实验输入，检测多模式之间的任何差异。
    @param runs 同一场地的全部场次。
    @return 每个采样时刻的时间、回波和两路当前中心，不包含未来预测。
    """
    signatures = []
    for run in runs:
        for row in run["frames"]:
            centers = {key: {item["id"]: item["center"] for item in row[key]["observed"]}
                       for key in ("mapping", "oracle")}
            signatures.append(dict(stamp_ns=row["stamp_ns"], echoes=row["echoes"], centers=centers))
    return signatures


def main():
    """@brief 校验八份回放真值、环境、身份和中心一致性，未通过时不发布对照。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("directory", type=Path)
    root = parser.parse_args().directory
    results = {}
    truth = None
    for environment in ENVIRONMENTS:
        results[environment] = {}
        reference = None
        for mode in MODES:
            trace = load(root / f"{environment}_{mode}.json.gz")
            settings = trace["settings"]
            runs = trace["runs"]
            if settings["environment"] != environment or settings["mode"] != mode or len(runs) != settings["episodes"]:
                raise ValueError(settings)
            current = [run["objects"] for run in runs]
            if truth is not None and truth != current:
                raise ValueError("Ground truth changed between experiments")
            truth = current
            observations = inputs(runs)
            if reference is not None and reference != observations:
                raise ValueError(f"Different observations for {environment}/{mode}")
            reference = observations
            results[environment][mode] = {name: evaluate(runs, name) for name in ("oracle", "mapping")}
    (root / "metrics.json").write_text(json.dumps(results, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
