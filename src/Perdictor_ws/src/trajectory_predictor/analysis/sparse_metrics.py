"""对照上版前端，核实稀疏目标命中和真实长遮挡期间的身份连续性。"""
import argparse
import json
from pathlib import Path
import shutil

from flight_metrics import read, verify
from forest_occlusion import blocked_mask, confirmed
from recovery_metrics import MAIN_SEED, CHECK_SEED, LONG_GAP, OUTPUT as PRIOR, events, event_score, metrics, paired, timeline
from scene_metrics import ENVIRONMENTS, load
from scene_view import BAG
from perdictor.io.scene import flight_scans
from perdictor.simulation.scene import EVALUATION_FRAMES

OUTPUT = PRIOR.parent / "sparse"
PRIMARY = ("baseline", "full")
STAGES = ("baseline", "sparse", "motion", "full")
SPARSE_LIMIT = 6


def traces(root: Path, seed: int, env: str, tag: str) -> list:
    """@brief 检查 ROS 开关、时钟、设备及预期场次数。
    @param root 独立实验输出根目录。
    @param seed 障碍物种子。
    @param env 实验场地。
    @param tag 方案名，可含空场后缀。
    @return 相同配置契约下的原始场次，开关不符时拒绝读取。
    """
    cfg = load(root / f"{seed}-{env}-{tag}.json.gz")["settings"]
    mode = tag.split("-")[0]
    flags = dict(learned=True, adaptive_range=True, search=True, occlusion=True,
                 accumulate=mode != "baseline", imm=mode in ("motion", "full"), reidentify=mode == "full")
    if any(cfg[key] != value for key, value in flags.items()):
        raise ValueError(cfg)
    return read(root, seed, env, tag)


def sparse_bins(runs: list) -> dict:
    """@brief 分解每种稀疏回波数，并独立统计同一 ID 改变匹配对象的次数。
    @param runs 同一算法的全部实验。
    @return 各回波数的有效分母、实测命中与跨对象复用计数。
    """
    counts = {size: dict(total=0, hits=0) for size in range(1, SPARSE_LIMIT + 1)}
    reused = 0
    for run in runs:
        tracks = timeline(run)
        owners = {}
        for frame in range(EVALUATION_FRAMES):
            for target, track in enumerate(tracks):
                count = track["echoes"][frame]
                key = track["ids"][frame]
                if count in counts:
                    counts[count]["total"] += 1
                    counts[count]["hits"] += int(key is not None)
                if key is not None:
                    reused += int(key in owners and owners[key] != target)
                    owners[key] = target
    return dict(counts=counts, transfers=reused)


def occlusions(runs: list, masks: list) -> list:
    """@brief 仅使用每帧均有更近首交的完整失联区间，标注身份是否被其他真值使用。
    @param runs 同一方案的场次，已核对点云和对象。
    @param masks 由相同场景生成的几何遮挡矩阵集合。
    @return 按场次和真值顺序排列的遮挡事件，含目标行号与首个零回波帧。
    """
    records = []
    for episode, (run, mask) in enumerate(zip(runs, masks)):
        tracks = timeline(run)
        for gap in events(tracks):
            if not confirmed(gap, mask):
                continue
            start = gap["start"]
            end = start + gap["frames"]
            target = gap["target"]
            prior = [key for key in tracks[target]["ids"][:start] if key is not None]
            clean = gap["same"] and not any(prior[-1] in other["ids"][start:end]
                                            for index, other in enumerate(tracks) if index != target)
            records.append(dict(gap, episode=episode, clean=clean))
    return records


def summarize(records: list) -> dict:
    """@brief 分离全部遮挡与至少八个连续无回波帧的长遮挡。
    @param records 已按统一真值或共同起跟条件选定的事件。
    @return 失联前跟踪、重现后检出、前后同号和区间无其他归属的数量。
    """
    long = [item for item in records if item["frames"] >= LONG_GAP]
    return dict(all=event_score(records), long=event_score(long), long_clean=sum(item["clean"] for item in long))


def compare(root: Path, seed: int, env: str, scans: list) -> dict:
    """@brief 执行同输入校验，分别统计全部、共同命中与共同失联前已跟踪的目标。
    @param root ROS 结果路径。
    @param seed 轨迹随机种子。
    @param env 场地标识。
    @param scans 完整静态森林背景和位姿。
    @return 同一场地各阶段统计及配对误差，历史基线漂移则报错。
    """
    baseline = traces(root, seed, env, "baseline")
    if seed == MAIN_SEED:
        saved = load(PRIOR / f"{env}_full.json.gz")["runs"]
        verify(saved, baseline)
        for old, new in zip(saved, baseline):
            if any(left["mapping"] != right["mapping"] for left, right in zip(old["frames"], new["frames"])):
                raise ValueError("Prior checkpoint or baseline changed")

    # 同一场景只做一次几何复核，所有算法共享逐目标可见性。
    masks = [blocked_mask(run, scans) for run in baseline] if env == "forest" else []
    report = {}
    all_gaps = {}
    for tag in STAGES if seed == MAIN_SEED else PRIMARY:
        runs = traces(root, seed, env, tag)
        verify(baseline, runs)
        report[tag] = dict(metrics(runs), **sparse_bins(runs))
        if masks:
            all_gaps[tag] = occlusions(runs, masks)
            report[tag]["blocked"] = summarize(all_gaps[tag])
        if tag == "full":
            shared = paired(baseline, runs)
            shared["baseline"] = shared.pop("previous")
            report["paired"] = shared

    # 固定失联前双方共同拥有身份的事件，防止起跟量变化混入保号率。
    if masks:
        common = [left["tracked"] and right["tracked"]
                  for left, right in zip(all_gaps["baseline"], all_gaps["full"])]
        for tag in PRIMARY:
            report[tag]["common"] = summarize([gap for gap, keep in zip(all_gaps[tag], common) if keep])
            report[tag]["long_cases"] = [gap for gap in all_gaps[tag] if gap["frames"] >= LONG_GAP]
    return report


def main():
    """@brief 验证双种子对照与静态负样本，归档主种子视频所用完整轨迹。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    root = parser.parse_args().root
    scans = flight_scans(BAG)
    report = {seed: {env: compare(root, seed, env, scans) for env in ENVIRONMENTS}
              for seed in (MAIN_SEED, CHECK_SEED)}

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
