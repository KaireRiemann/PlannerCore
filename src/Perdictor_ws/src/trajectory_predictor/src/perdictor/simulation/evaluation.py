"""对齐预报发布时刻进行一对一分配，严禁按未来误差选择预测。"""
from dataclasses import dataclass
from typing import Optional

import numpy as np
from scipy.optimize import linear_sum_assignment

from perdictor.core.model import HORIZON, XYZ
from perdictor.simulation.scene import EVALUATION_FRAMES, LENGTH, WARMUP

CELL_M = .25
TOLERANCE_M = .5
READY_COUNT = 4


@dataclass(frozen=True)
class Sample:
    shape: str
    motion: str
    lane: int
    echoes: int
    switched: bool
    bridged: bool
    observations: int
    error_m: Optional[np.ndarray]

    def isValid(self) -> bool:
        """@brief 缺测无误差，检出须持有从当前中心到末端的完整距离序列。
        @return 计数和三维距离结构一致时返回真。
        """
        if self.echoes < 0 or self.observations < 0:
            return False
        if self.error_m is None:
            return self.observations == 0 and not self.switched
        return (not self.bridged and self.observations > 0 and self.error_m.shape == (HORIZON + 1,)
                and bool(np.isfinite(self.error_m).all()))


def match(objects: list, frame: int, candidates: list) -> dict:
    """@brief 在真值半尺寸外扩半格的逐轴门限内最大化匹配数，再最小化三维距离。
    @param objects 实体真值记录。
    @param frame 当前动态段帧号。
    @param candidates 实测候选，允许为空。
    @return 真值 ID 到实测候选的部分映射。
    """
    if not candidates:
        return {}
    truth = np.asarray([body["centers"][frame] for body in objects])
    limits = np.asarray([body["half"] for body in objects]) + CELL_M / 2
    centers = np.asarray([item["center"] for item in candidates])
    delta = truth[:, None, :] - centers[None, :, :]
    valid = (np.abs(delta) <= limits[:, None, :]).all(axis=-1)
    costs = np.linalg.norm(delta, axis=-1)
    penalty = (min(costs.shape) + 1) * (costs.max() + CELL_M)
    rows, columns = linear_sum_assignment(np.where(valid, costs, penalty))
    return {objects[row]["id"]: candidates[col] for row, col in zip(rows, columns) if valid[row, col]}


def visible_match(objects: list, row: dict) -> dict:
    """@brief 仅在有截获回波的真值集合上做一对一分配，避免近邻树木产生伪命中。
    @param objects 场次全部目标，世界系米。
    @param row 反序列化的当帧记录，计数字典使用字符串键。
    @return 有回波真值 ID 与观测之间的匹配，空集时返回空字典。
    """
    visible = [body for body in objects if row["echoes"][str(body["id"])] > 0]
    if not visible:
        return {}
    return match(visible, row["frame"], row["mapping"]["observed"])


def assess(body: dict, row: dict, item: Optional[dict], previous: dict, estimates: dict) -> Sample:
    """@brief 记录一次真正的检测机会，丢失时不以零误差代替。
    @param body 单个真值对象。
    @param row 同一采样时刻的两路 ROS 记录。
    @param item 已完成分配的预测，未匹配为空。
    @param[in,out] previous 本段各目标上次成功匹配的编号。
    @param estimates 缺测轨迹编号到当前插值位置的映射（米）。
    @return 一条用于分组统计的样本，未来真值不足或预测异常则抛出异常。
    """
    identity = body["id"]
    frame = row["frame"]
    prior = previous.get(identity)
    echoes = row["echoes"][str(identity)]
    truth = np.asarray(body["centers"][frame:frame + HORIZON + 1])
    if item is None:
        # 只接受原 ID 且在同一门限内的短时插值，单列计数。
        limit = np.asarray(body["half"]) + CELL_M / 2
        bridged = prior in estimates and bool((np.abs(estimates[prior] - truth[0]) <= limit).all())
        return Sample(body["shape"], body["motion"], identity, echoes, False, bridged, 0, None)

    path = np.asarray([item["center"], *item["future"]])
    if path.shape != (HORIZON + 1, XYZ) or truth.shape != path.shape:
        raise ValueError("Missing forecast or ground truth")
    error_m = np.linalg.norm(path - truth, axis=1)
    changed = prior is not None and item["id"] != prior
    previous[identity] = item["id"]
    return Sample(body["shape"], body["motion"], identity, echoes, changed, False, item["count"], error_m)


def collect(run: dict, branch: str, require_echo: bool = False) -> list:
    """@brief 分场次重置身份历史，仅评价有完整未来真值的时刻。
    @param run 同一场景的时间序列。
    @param branch oracle 按外部真值 ID，mapping 按门限匹配。
    @param require_echo 为真时实测匹配要求该目标当帧有回波，零回波仍计入漏检分母。
    @return 所有检测机会，包含零回波和丢失。
    """
    objects = run["objects"]
    if branch not in ("mapping", "oracle"):
        raise ValueError(branch)
    if [row["frame"] for row in run["frames"]] != list(range(-WARMUP, LENGTH)):
        raise ValueError("Incomplete or unordered scene")
    samples = []
    previous = {}
    for row in run["frames"]:
        if not 0 <= row["frame"] < EVALUATION_FRAMES:
            continue
        observed = row[branch]["observed"]
        estimates = {item["id"]: np.asarray(item["center"]) for item in row[branch]["coasts"]}
        if branch == "oracle":
            assigned = {item["id"]: item for item in observed}
            if set(assigned) != {body["id"] for body in objects}:
                raise ValueError("Incomplete reference response")
        elif require_echo:
            assigned = visible_match(objects, row)
        else:
            assigned = match(objects, row["frame"], observed)
        for body in objects:
            sample = assess(body, row, assigned.get(body["id"]), previous, estimates)
            if not sample.isValid():
                raise ValueError("Invalid prediction")
            samples.append(sample)
    return samples


def summary(samples: list) -> dict:
    """@brief 并列报告匹配条件下的误差与所有真值机会上的覆盖率。
    @param samples 非空样本组。
    @return 误差单位米，缺少任何检出时省略条件误差，覆盖率为零。
    """
    measured = [sample for sample in samples if sample.error_m is not None]
    result = dict(total=len(samples), matched=len(measured),
                  switches=sum(sample.switched for sample in samples),
                  no_echo=sum(sample.echoes == 0 for sample in samples),
                  matched_without_echo=sum(sample.echoes == 0 for sample in measured),
                  bridged=sum(sample.bridged for sample in samples),
                  within_rate=[0.] * HORIZON)
    if not measured:
        return result

    # 当前中心仅用于定位误差，从下一时刻开始计算 ADE 和 FDE。
    distances = np.stack([sample.error_m for sample in measured])
    future = distances[:, 1:]
    within = (future <= TOLERANCE_M).sum(axis=0)
    result.update(center_m=float(distances[:, 0].mean()), ade_m=float(future.mean()),
                  fde_m=float(future[:, -1].mean()), p95_m=float(np.quantile(future[:, -1], .95)),
                  by_step_m=future.mean(axis=0).tolist(), within_rate=(within / len(samples)).tolist())
    return result


def evaluate(runs: list, branch: str, require_echo: bool = False) -> dict:
    """@brief 对一条预测链路做全量、分组和可用历史长度对照。
    @param runs 同环境的独立场次。
    @param branch oracle 或 mapping。
    @param require_echo 为真时实测匹配要求该目标当帧有回波，零回波仍计入漏检分母。
    @return 总数、未分配候选数、运动和形状等分层统计。
    """
    samples = [sample for run in runs for sample in collect(run, branch, require_echo)]
    records = [row[branch] for run in runs for row in run["frames"] if 0 <= row["frame"] < EVALUATION_FRAMES]
    result = summary(samples)
    result["extra"] = sum(len(record["observed"]) for record in records) - result["matched"]
    result["coasts"] = sum(len(record["coasts"]) for record in records)
    # 将真值输入限制到相同时间和目标，排除可见性选择导致的样本差异。
    if branch == "mapping":
        oracle = [sample for run in runs for sample in collect(run, "oracle")]
        paired = [ideal for ideal, actual in zip(oracle, samples) if actual.error_m is not None]
        result["paired_oracle"] = summary(paired)
    result["ready"] = summary([sample for sample in samples if sample.observations >= READY_COUNT])
    for field in ("shape", "motion", "lane"):
        values = sorted({getattr(item, field) for item in samples})
        result[field] = {key: summary([item for item in samples if getattr(item, field) == key])
                         for key in values}
    return result
