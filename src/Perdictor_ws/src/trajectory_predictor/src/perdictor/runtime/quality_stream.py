"""按同一观测时刻批量推理，质量筛选只影响发布和外推缓存。"""
from typing import Optional

import torch

from perdictor.core.evidence import QualityWindow, SEEN
from perdictor.core.model import Forecast
from perdictor.core.quality import CenterNet, QualityNet
from perdictor.core.tracking import Positions, Tracking
from perdictor.runtime.stream import Stream, Trajectory


class QualityStream(Stream):
    def __init__(self, config: Tracking, baseline: Forecast, device: str, network: QualityNet,
                 forecast: bool, screen: bool, center: Optional[CenterNet] = None):
        """@brief 将预测和可靠度门限独立控制，保留只筛选时的原始预测用于消融。
        @param config 历史及外推时限。
        @param baseline 原预测模型，和质量网络在同一设备。
        @param device 推理设备 cpu 或 cuda。
        @param network 已校准的质量网络。
        @param forecast 是否用质量感知残差替代原预测。
        @param screen 是否抑制低可靠度观测。
        @param center 可选中心校正器，开启时只修正发布中心，不回灌跟踪器。
        """
        super().__init__(config, baseline, device)
        self.window = QualityWindow(config.max_gap_s)
        self.network = network.eval()
        self.forecast = forecast
        self.screen = screen
        self.center = center
        self.positions = {}

    @torch.inference_mode()
    def update_quality(self, stamp_ns: int, targets: Positions, evidence: dict) -> dict:
        """@brief 更新同戳候选历史，拒绝发布的候选不能触发或维持缺测外推。
        @param stamp_ns 严格递增采样时间，纳秒。
        @param targets 前端全部实测中心，世界系米。
        @param evidence 与目标完全对齐的实测质量快照。
        @return 通过质量门限的预测映射，空帧仍推进时轴；非法输入抛异常。
        """
        batch = self.window.push(stamp_ns, targets, evidence)
        self.positions = targets.copy()
        forecasts = {}
        if self.forecast:
            self.last_ns = stamp_ns
        else:
            forecasts = self.measure(stamp_ns, targets)
        if targets:
            features = torch.as_tensor(batch, device=self.device)
            output = self.network.predict(features, self.screen)
            if not output.isValid():
                raise ValueError("Invalid probabilistic forecast")
            accepted = (output.logit >= self.network.threshold).cpu().numpy()
            if self.center is not None:
                shift, logits = self.center(features)
                if not torch.isfinite(shift).all() or not torch.isfinite(logits).all():
                    raise ValueError("Invalid center estimate")
                accepted &= (logits >= self.center.threshold).cpu().numpy()
                for key, change in zip(targets, shift.cpu().numpy()):
                    self.positions[key] = targets[key] + change

            displacement = output.displacement_m.cpu().numpy()
            radius = output.radius_m.cpu().numpy()

            # 短历史保留质量网络的速度先验和宽区间，禁止把分位数半径当目标尺寸。
            for row, key in enumerate(targets):
                if self.screen and not accepted[row]:
                    forecasts.pop(key, None)
                    continue
                if self.forecast:
                    count = int(batch[row, :, SEEN].sum())
                    future = targets[key] + displacement[row]
                    item = Trajectory("quality", count, future, radius[row].copy())
                    if not item.isValid():
                        raise ValueError("Invalid quality trajectory")
                    forecasts[key] = item
        self.advance(stamp_ns, self.positions, forecasts)
        return forecasts
