"""同一目标、同一回波序列上的重捕获与跟踪覆盖评估。"""
import argparse
import json
from pathlib import Path
import shutil

import numpy as np
from scipy.optimize import linear_sum_assignment

from flight_metrics import MAIN_SEED, CHECK_SEED, OUTPUT as FLIGHT, read, score, verify
from scene_metrics import ENVIRONMENTS, load
from perdictor.simulation.evaluation import collect, summary, visible_match
from perdictor.simulation.scene import EVALUATION_FRAMES, WARMUP

OUTPUT = FLIGHT.parent / "recovery"
PRIMARY = ("previous", "full")
VARIANTS = ("previous", "patch", "range", "search", "full")
WINDOW = 3
LONG_GAP = 8
ECHO_BINS = (1, 4, 7, 14, 30, 60)


def checked(root: Path, seed: int, env: str, tag: str) -> list:
    """@brief 验证实验开关与命名、帧数及预测头一致。
    @param root ROS 压缩文件目录。
    @param seed 随机种子。
    @param env 环境名。
    @param tag 算法与空场标志。
    @return 完整轨迹数组，开关或时轴不一致拒绝比较。
    """
    cfg = load(root / f"{seed}-{env}-{tag}.json.gz")["settings"]
    method = tag.split("-")[0]
    expected = dict(learned=method != "previous", adaptive_range=method != "patch",
                    search=method not in ("patch", "range"), occlusion=method in PRIMARY)
    if any(cfg[key] != value for key, value in expected.items()):
        raise ValueError(cfg)
    return read(root, seed, env, tag)


def timeline(run: dict) -> list:
    """@brief 仅按实测且有真值回波的一对一匹配建立逐目标时间线。
    @param run 一场含完整观测与真值的实验。
    @return 每个真值的逐帧回波数和可空轨迹编号，外推不计入。
    """
    rows = run["frames"][WARMUP:WARMUP + EVALUATION_FRAMES]
    matches = [visible_match(run["objects"], row) for row in rows]
    tracks = []
    for body in run["objects"]:
        identity = body["id"]
        tracks.append(dict(echoes=[row["echoes"][str(identity)] for row in rows],
                           ids=[pairs[identity]["id"] if identity in pairs else None for pairs in matches]))
    return tracks


def adjacent(track: dict, index: int, direction: int):
    """@brief 在紧邻的连续有回波段中取最近的有效 ID，禁止跨越第二次失联。
    @param track 单个目标的回波与关联时序。
    @param index 紧邻无回波段的首个可见帧。
    @param direction 沿时间向前或向后取样的有符号步长。
    @return 三帧窗口内最近的 ID，未匹配时返回空。
    """
    for offset in range(WINDOW):
        slot = index + offset * direction
        if not 0 <= slot < len(track["ids"]) or not track["echoes"][slot]:
            break
        if track["ids"][slot] is not None:
            return track["ids"][slot]
    return None


def events(tracks: list) -> list:
    """@brief 提取两侧有回波的连续零回波区间，排除无法观察重现的开头和结尾。
    @param tracks 同一场次的实测时间线。
    @return 保持真值顺序的事件集合，与检测成功与否无关。
    """
    intervals = []
    for target, track in enumerate(tracks):
        visible = np.flatnonzero(track["echoes"])
        for left, right in zip(visible, visible[1:]):
            if right == left + 1:
                continue
            before = adjacent(track, left, -1)
            after = adjacent(track, right, 1)
            intervals.append(dict(target=target, start=int(left + 1), frames=int(right - left - 1),
                                  tracked=before is not None,
                                  found=after is not None, same=before is not None and before == after))
    return intervals


def continuity(tracks: list) -> int:
    """@brief 每场仅允许一个预测编号对应一个真值，计算可一致解释的匹配数。
    @param tracks 单场按严格几何门限得到的各真值时间线。
    @return 全局一对一分配后的匹配总数，碎片化或串号会损失匹配。
    """
    keys = sorted({key for track in tracks for key in track["ids"] if key is not None})
    if not keys:
        return 0
    counts = np.array([[track["ids"].count(key) for key in keys] for track in tracks])
    rows, cols = linear_sum_assignment(-counts)
    return int(counts[rows, cols].sum())


def event_score(items: list) -> dict:
    """@brief 分开统计失联前已跟踪、重现后检出、前后身份相同。
    @param items 按真值选择的事件集。
    @return 计数，零分母不生成比例。
    """
    return dict(total=len(items), tracked=sum(item["tracked"] for item in items),
                found=sum(item["found"] for item in items), same=sum(item["same"] for item in items))


def metrics(runs: list) -> dict:
    """@brief 汇总帧级指标、回波分层、身份稳定性与遮挡代理事件。
    @param runs 同一环境与算法的所有实验。
    @return 复用原始匹配和预测误差口径的可序列化结果。
    """
    result = score(runs)
    series = [timeline(run) for run in runs]
    gaps = [item for tracks in series for item in events(tracks)]
    result["returns"] = event_score(gaps)
    result["long_returns"] = event_score([item for item in gaps if item["frames"] >= LONG_GAP])
    result["consistent"] = sum(continuity(tracks) for tracks in series)
    result["echo_bins"] = {}
    samples = [item for run in runs for item in collect(run, "mapping", True)]
    for lower, upper in zip(ECHO_BINS, (*ECHO_BINS[1:], float("inf"))):
        members = [item for item in samples if lower <= item.echoes < upper]
        result["echo_bins"][lower] = dict(total=len(members), matched=sum(
            item.error_m is not None for item in members))
    return result


def paired(previous: list, current: list) -> dict:
    """@brief 仅用共同检出或失联前共同跟踪的事件作配对复核。
    @param previous 旧方案全部场次。
    @param current 新方案相同输入。
    @return 共同目标的条件误差、恢复和回退，以及共同失联事件的保号结果。
    """
    samples = [[item for run in runs for item in collect(run, "mapping", True)] for runs in (previous, current)]
    shared = [index for index, (old, new) in enumerate(zip(*samples))
              if old.error_m is not None and new.error_m is not None]
    old_count, new_count = [sum(item.error_m is not None for item in group) for group in samples]
    changes = dict(gained=new_count - len(shared), lost=old_count - len(shared))

    # 在两条链路均有失联前身份的事件上对照，避免将更高的起跟率误作保号改善。
    intervals = [[gap for run in runs for gap in events(timeline(run))] for runs in (previous, current)]
    common = [index for index, (old, new) in enumerate(zip(*intervals)) if old["tracked"] and new["tracked"]]
    for name, group, gaps in zip(PRIMARY, samples, intervals):
        changes[name] = summary([group[index] for index in shared])
        eligible = [gaps[index] for index in common]
        changes[name]["returns"] = event_score(eligible)
        changes[name]["long_returns"] = event_score([item for item in eligible if item["frames"] >= LONG_GAP])
    return changes


def measure(root: Path, seed: int, env: str) -> dict:
    """@brief 校验同输入和旧版历史结果，输出逐方案对比。
    @param root 数据目录。
    @param seed 场次种子。
    @param env 场地。
    @return 汇总指标和同一时刻对照。
    """
    baseline = checked(root, seed, env, "previous")
    if seed == MAIN_SEED:
        saved = load(FLIGHT / f"{env}_mobile.json.gz")["runs"]
        verify(saved, baseline)
        for old, new in zip(saved, baseline):
            if [row["mapping"] for row in old["frames"]] != [row["mapping"] for row in new["frames"]]:
                raise ValueError("Mobile baseline changed")
    # 主种子另外隔离遮挡策略相对局部搜索的增益。
    output = {}
    for tag in VARIANTS if seed == MAIN_SEED else PRIMARY:
        runs = checked(root, seed, env, tag)
        verify(baseline, runs)
        output[tag] = metrics(runs)
        if tag == "full":
            output["paired"] = paired(baseline, runs)
            if seed == MAIN_SEED:
                search = checked(root, seed, env, "search")
                contrast = paired(search, runs)
                contrast["search"] = contrast.pop("previous")
                output["occlusion_effect"] = contrast
    return output


def main():
    """@brief 仅在所有核验成功后发布逐帧数据，静态飞行包括预热帧。"""
    parser = argparse.ArgumentParser()
    parser.add_argument("root", type=Path)
    root = parser.parse_args().root
    report = {seed: {env: measure(root, seed, env) for env in ENVIRONMENTS}
              for seed in (MAIN_SEED, CHECK_SEED)}
    report["empty"] = {}
    OUTPUT.mkdir(parents=True, exist_ok=True)
    for env in ENVIRONMENTS:
        report["empty"][env] = {}
        previous = checked(root, MAIN_SEED, env, "previous-empty")
        for tag in PRIMARY:
            empty = checked(root, MAIN_SEED, env, tag + "-empty")
            verify(previous, empty)
            rows = empty[0]["frames"]
            report["empty"][env][tag] = dict(frames=len(rows), candidates=sum(
                len(row["mapping"]["observed"]) for row in rows))
            shutil.copyfile(root / f"{MAIN_SEED}-{env}-{tag}.json.gz", OUTPUT / f"{env}_{tag}.json.gz")
    (OUTPUT / "benchmark.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
