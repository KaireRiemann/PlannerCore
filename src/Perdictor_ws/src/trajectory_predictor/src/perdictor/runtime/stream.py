"""流式目标历史，分离当前观测、匀速基线和学习预测。"""
from collections import deque
from dataclasses import dataclass
from typing import Dict, Optional

import numpy as np
import torch

from perdictor.core.model import Forecast, HISTORY, HORIZON, History, SENSOR_STEP_S, XYZ, encode
from perdictor.core.tracking import NS_PER_S, Positions, Tracking


@dataclass(frozen=True)
class Trajectory:
    method: str
    observations: int
    future_m: np.ndarray
    radius90_m: Optional[np.ndarray] = None

    def isValid(self) -> bool:
        """@brief 检查输出形状、数值和有效观测数。
        @return 合法三维轨迹返回真。
        """
        if self.radius90_m is not None:
            if self.radius90_m.shape != (HORIZON,) or not np.isfinite(self.radius90_m).all():
                return False
            if not (self.radius90_m > 0).all():
                return False
        return (1 <= self.observations <= HISTORY and self.future_m.shape == (HORIZON, XYZ)
                and bool(np.isfinite(self.future_m).all()))


@dataclass(frozen=True)
class CoastEstimate:
    observed_ns: int
    estimated_m: np.ndarray


@dataclass(frozen=True)
class LastForecast:
    observed_ns: int
    path_m: np.ndarray


class Stream:
    def __init__(self, config: Tracking, model: Forecast, device: str):
        """@brief 创建单写者预测流，使用独立历史，不保存网络隐状态。
        @param config 历史门限配置。
        @param model 已载入的 10 Hz 模型，设备由调用方设置。
        @param device 模型所在推理设备。
        """
        if not config.isValid():
            raise ValueError("Invalid tracking config")
        self.config = config
        self.frames = deque(maxlen=HISTORY)
        self.model = model.eval()
        self.device = device
        self.last_ns = None
        self.cache: Dict[int, LastForecast] = {}
        self.coasts: Dict[int, CoastEstimate] = {}

    def history(self, targets: Positions) -> History:
        """@brief 从当前帧向前对齐同一目标，超时的旧 ID 不继承历史。
        @param targets 当前可见目标，顺序决定输出行。
        @return 单一设备的批量历史；启动时左侧用无效槽补齐。
        """
        shape = (len(targets), HISTORY)
        seen = np.zeros(shape, dtype=bool)
        points = np.zeros((*shape, XYZ), dtype=np.float32)
        latest_ns = self.last_ns
        times = np.array([(stamp - latest_ns) / NS_PER_S for stamp, _ in self.frames])
        padding = times.min() - np.arange(HISTORY - len(times), 0, -1) * SENSOR_STEP_S
        timeline = np.concatenate([padding, times]).astype(np.float32)

        # 时间空洞保留为缺测。超过关联期限后停止向前取样。
        for row, target_id in enumerate(targets):
            last_ns = latest_ns
            for age, (stamp, frame) in enumerate(reversed(self.frames)):
                if (last_ns - stamp) / NS_PER_S > self.config.max_gap_s:
                    break
                if target_id in frame:
                    points[row, HISTORY - age - 1] = frame[target_id]
                    seen[row, HISTORY - age - 1] = True
                    last_ns = stamp
        return History(torch.as_tensor(points, device=self.device),
                       torch.as_tensor(timeline, device=self.device).expand(shape),
                       torch.as_tensor(seen, device=self.device))

    def update(self, stamp_ns: int, targets: Positions) -> Dict[int, Trajectory]:
        """@brief 单写者推进有效帧，缺测时从最后一条真实预测插值，不更新观测历史。
        @param stamp_ns 同步消息采样时刻（纳秒），不得倒退。
        @param targets 当前可见中心（世界系米），允许为空。
        @return 仅当前真实观测的预测。缺测估计另存于 coasts，下一帧替换。非法输入抛异常。
        """
        forecasts = self.measure(stamp_ns, targets)
        self.advance(stamp_ns, targets, forecasts)
        return forecasts

    def advance(self, stamp_ns: int, targets: Positions, forecasts: Dict[int, Trajectory]):
        """@brief 仅缓存已接受的预测，当前被拒绝的候选同时取消相同 ID 的旧外推。
        @param stamp_ns 当前采样纳秒，严格递增。
        @param targets 完整实测候选，世界系米，包括被质量筛选拒绝的 ID。
        @param forecasts 本帧最终发布的预测，按目标 ID 对齐。
        """
        self.coasts = {}
        # 禁止用本次外推刷新生存时间，超过预测时域也不延长末点。
        for key, saved in list(self.cache.items()):
            elapsed_s = (stamp_ns - saved.observed_ns) / NS_PER_S
            if key in targets or elapsed_s > min(self.config.max_gap_s, HORIZON * SENSOR_STEP_S):
                del self.cache[key]
                continue
            step = min(elapsed_s / SENSOR_STEP_S, HORIZON)
            lower = int(step)
            upper = min(lower + 1, HORIZON)
            fraction = step - lower
            point = (1 - fraction) * saved.path_m[lower] + fraction * saved.path_m[upper]
            self.coasts[key] = CoastEstimate(saved.observed_ns, point)

        # 单次回波没有速度依据，不对其做连续输出。独立拷贝避免调用者修改缓存。
        for key, prediction in forecasts.items():
            if prediction.observations >= 2 and prediction.isValid():
                path = np.vstack((targets[key], prediction.future_m))
                self.cache[key] = LastForecast(stamp_ns, path)

    @torch.inference_mode()
    def measure(self, stamp_ns: int, targets: Positions) -> Dict[int, Trajectory]:
        """@brief 对同一世界系所有可见目标批量推理，仅在本次有观测时输出。
        @param stamp_ns 当前采样时刻（纳秒），必须严格递增。
        @param targets 编号到三维中心（米）的映射；内部复制，空帧推进时间。
        @return 与输入 ID 对齐的预测。异常时间或坐标抛异常，单次命中只给静止假设。
        """
        if stamp_ns <= 0 or (self.last_ns is not None and stamp_ns <= self.last_ns):
            raise ValueError("Non-increasing timestamp")
        if any(point.shape != (XYZ,) or not np.isfinite(point).all() for point in targets.values()):
            raise ValueError("Invalid position")
        # 长时间中断后丢弃旧时间轴，避免左侧无效槽携带异常大的相对时间。
        if self.last_ns is not None and (stamp_ns - self.last_ns) / NS_PER_S > self.config.max_gap_s:
            self.frames.clear()
        self.last_ns = stamp_ns
        self.frames.append((stamp_ns, {key: point.copy() for key, point in targets.items()}))
        if not targets:
            return {}

        # 没有速度观测时明确标记 hold，达到最小支持数前只使用 CV。
        history = self.history(targets)
        counts = history.seen.sum(1).cpu().numpy()
        results = {}
        ready = []
        for row, target_id in enumerate(targets):
            if counts[row] == 1:
                future = np.tile(targets[target_id], (HORIZON, 1))
                results[target_id] = Trajectory("hold", 1, future)
            else:
                ready.append(row)
        if not ready:
            return results

        # 所有可拟合目标共享一次前向，单个非有限预测回退到自身匀速解。
        batch = History(history.points_m[ready], history.times_s[ready], history.seen[ready])
        data = encode(batch, SENSOR_STEP_S)
        if counts.max() >= self.config.network_observations:
            predictions = self.model(data.features, data.anchor_m, data.baseline_m).cpu().numpy()
        else:
            predictions = data.baseline_m.cpu().numpy()
        ids = list(targets)
        for index, row in enumerate(ready):
            count = int(counts[row])
            item = Trajectory(self.model.mode, count, predictions[index])
            if count < self.config.network_observations or not item.isValid():
                item = Trajectory("cv", count, data.baseline_m[index].cpu().numpy())
            results[ids[row]] = item
        return results
