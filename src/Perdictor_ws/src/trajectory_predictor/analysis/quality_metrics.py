"""核对同帧候选，按可见目标统计预测误差和逐步半径的实际覆盖。"""
import argparse
import json
from pathlib import Path
import shutil

import numpy as np

from flight_metrics import read, verify, MAIN_SEED, CHECK_SEED
from forest_occlusion import blocked_mask
from recovery_metrics import metrics, paired
from scene_metrics import ENVIRONMENTS, load
from scene_view import BAG
from sparse_metrics import PRIMARY, SPARSE_LIMIT, OUTPUT as PRIOR, sparse_bins, occlusions, summarize
from perdictor.core.model import HORIZON
from perdictor.core.quality import MAX_SHIFT_M
from perdictor.io.scene import flight_scans
from perdictor.simulation.evaluation import visible_match, collect, summary
from perdictor.simulation.scene import EVALUATION_FRAMES

OUTPUT = PRIOR.parent / "quality"
HOLDOUT_SEED = 74961
STAGES = ("baseline", "forecast", "screen", "joint", "full")
INTERVAL = ("forecast", "joint", "full")
SCREEN = ("screen", "joint", "full")
ROUNDING_M = 1e-6


def traces(root: Path, seed: int, env: str, tag: str) -> list:
    """@brief 逐项校验开关、CUDA、场次和时轴，异常拒绝合并。
    @param root ROS 输出目录。
    @param seed 轨迹种子。
    @param env 场地名称。
    @param tag 消融版本，可含空场后缀。
    @return 同一算法同种子的独立回放。
    """
    cfg = load(root / f"{seed}-{env}-{tag}.json.gz")["settings"]
    mode = tag.split("-")[0]
    flags = dict(learned=True, adaptive_range=True, search=True, occlusion=True, accumulate=True,
                 imm=True, reidentify=True, quality=mode in INTERVAL, screen=mode in SCREEN, refine=mode == "full")
    if any(cfg[key] != value for key, value in flags.items()):
        raise ValueError(cfg)
    return read(root, seed, env, tag)


def validate(old: dict, new: dict, tag: str) -> set:
    """@brief 检查候选守恒、校正限幅和半径契约，外推不得使用被拒编号。
    @param old 同一时刻未筛选的观测记录。
    @param new 本算法实测和外推。
    @param tag 消融版本。
    @return 当帧被拒的原始候选编号集合。
    """
    raw = {item["id"]: np.asarray(item["center"]) for item in old["observed"]}
    kept = {item["id"] for item in new["observed"]}
    rejected = set(new.get("rejected", []))
    excluded = kept | {item["id"] for item in new["coasts"]}
    if len(kept) != len(new["observed"]) or kept | rejected != raw.keys() or excluded & rejected:
        raise ValueError("Inconsistent filtered IDs")
    if rejected and tag not in SCREEN:
        raise ValueError("Unexpected screening")

    # 全方案只允许中心偏移，其余版本严格冻结前端位置。
    limit_m = MAX_SHIFT_M + ROUNDING_M if tag == "full" else 0.
    for item in new["observed"]:
        if np.linalg.norm(raw[item["id"]] - item["center"]) > limit_m:
            raise ValueError("Center mismatch")
        radius = np.asarray(item.get("radius90_m", []))
        steps = HORIZON if tag in INTERVAL else 0
        if radius.shape != (steps,) or not np.isfinite(radius).all() or not (radius > 0).all():
            raise ValueError("Invalid radius")
    return rejected


def coverage(rows: list) -> dict:
    """@brief 以一条已匹配轨迹为单位统计边际与整段覆盖，空组保留零计数。
    @param rows 未来各步三维误差与误差球半径，单位米。
    @return 分步均值、命中比例和所有时刻均落入球内的轨迹比例。
    """
    if not rows:
        return dict(count=0)
    errors = np.stack([row["error_m"] for row in rows])
    radii = np.stack([row["radius_m"] for row in rows])
    inside = errors <= radii
    return dict(count=len(rows), mean=float(inside.mean()), entire=float(inside.all(axis=1).mean()),
                by_step=inside.mean(axis=0).tolist(), radius_m=radii.mean(axis=0).tolist(),
                error_m=errors.mean(axis=0).tolist())


def audit(baseline: list, runs: list, tag: str) -> dict:
    """@brief 逐帧检查筛选损失，先匹配当前中心再评价未来误差。
    @param baseline 未筛选基线。
    @param runs 相同输入的待评算法。
    @param tag 方案名。
    @return 原匹配与原误报的剔除数、覆盖和分层误差。
    """
    rejected_hits = 0
    rejected_extras = 0
    rows = []
    for prior, run in zip(baseline, runs):
        objects = {body["id"]: body for body in run["objects"]}
        for old, new in zip(prior["frames"], run["frames"]):
            rejected = validate(old["mapping"], new["mapping"], tag)
            frame = new["frame"]
            if not 0 <= frame < EVALUATION_FRAMES:
                continue
            hits = {item["id"] for item in visible_match(run["objects"], old).values()}
            rejected_hits += len(hits & rejected)
            rejected_extras += len(rejected - hits)
            if tag not in INTERVAL:
                continue

            # 采用原真值回波数分层，与部署时用于校准的实际入簇点数严格区分。
            for key, item in visible_match(run["objects"], new).items():
                future = np.asarray(objects[key]["centers"][frame + 1:frame + HORIZON + 1])
                rows.append(dict(sparse=new["echoes"][str(key)] <= SPARSE_LIMIT,
                                 error_m=np.linalg.norm(future - item["future"], axis=1),
                                 radius_m=item["radius90_m"]))
    return dict(rejected_hits=rejected_hits, rejected_extras=rejected_extras, intervals=coverage(rows),
                sparse_intervals=coverage([row for row in rows if row["sparse"]]))


def compare(root: Path, seed: int, env: str, scans: list) -> dict:
    """@brief 冻结旧版对照，逐方案生成同输入、共同命中和几何长遮挡统计。
    @param root ROS 文件目录。
    @param seed 障碍物随机种子。
    @param env 场地标识。
    @param scans 森林静态回波和位姿。
    @return 当前环境各项指标及配对结果。
    """
    baseline = traces(root, seed, env, "baseline")
    if seed == MAIN_SEED:
        saved = load(PRIOR / f"{env}_full.json.gz")["runs"]
        verify(saved, baseline)
        for old, new in zip(saved, baseline):
            if any(left["mapping"] != right["mapping"] for left, right in zip(old["frames"], new["frames"])):
                raise ValueError("Prior baseline changed")

    masks = [blocked_mask(run, scans) for run in baseline] if env == "forest" else []
    report = {}
    for tag in STAGES if seed == MAIN_SEED else PRIMARY:
        runs = traces(root, seed, env, tag)
        verify(baseline, runs)
        data = dict(metrics(runs), **sparse_bins(runs), **audit(baseline, runs, tag))
        subset = [item for run in runs for item in collect(run, "mapping", True)
                  if 0 < item.echoes <= SPARSE_LIMIT]
        data["sparse"] = summary(subset)
        if masks:
            data["blocked"] = summarize(occlusions(runs, masks))
        report[tag] = data
        if tag == "full":
            shared = paired(baseline, runs)
            shared["baseline"] = shared.pop("previous")
            report["paired"] = shared
    return report


def main():
    """@brief 检查两种场地及静态负样本，归档主种子视频输入和完整指标。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    root = parser.parse_args().root
    scans = flight_scans(BAG)
    report = {seed: {env: compare(root, seed, env, scans) for env in ENVIRONMENTS}
              for seed in (MAIN_SEED, CHECK_SEED, HOLDOUT_SEED)}

    OUTPUT.mkdir(parents=True, exist_ok=True)
    report["empty"] = {}
    for env in ENVIRONMENTS:
        report["empty"][env] = {}
        baseline = traces(root, MAIN_SEED, env, "baseline-empty")
        for tag in PRIMARY:
            empty = traces(root, MAIN_SEED, env, tag + "-empty")
            verify(baseline, empty)
            rows = empty[0]["frames"]
            report["empty"][env][tag] = dict(frames=len(rows), candidates=sum(
                len(row["mapping"]["observed"]) for row in rows))
            shutil.copyfile(root / f"{MAIN_SEED}-{env}-{tag}.json.gz", OUTPUT / f"{env}_{tag}.json.gz")
    (OUTPUT / "benchmark.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
