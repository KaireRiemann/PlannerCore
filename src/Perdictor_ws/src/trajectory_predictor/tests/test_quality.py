"""实测质量编码、物理收缩、校准和发布边界回归。"""
from dataclasses import replace
from pathlib import Path
import unittest

import numpy as np
import torch

from perdictor.core.evidence import Evidence, QualityWindow, SEEN, POSITION
from perdictor.core.model import Forecast, HORIZON, XYZ, LATEST
from perdictor.core.quality import physics, MAX_SHIFT_M
from perdictor.core.tracking import NS_PER_S, Tracking
from perdictor.io.checkpoint import load_quality, load_center
from perdictor.runtime.quality_stream import QualityStream

WEIGHTS = Path(__file__).resolve().parents[1] / "weights/quality.pt"
ZERO = np.zeros(XYZ)
UNIT = np.ones(XYZ)
TICK_NS = NS_PER_S // 10
KEY = 17
# CPU 与 GPU 归约顺序及 cuDNN 混合精度差异，允许十分之一毫米。
DEVICE_TOLERANCE_M = 1e-4
SAMPLE = Evidence(points=4, strong=3, patch_score=.6, sparse_score=.75,
                  cv_probability=.7, brake_probability=.3, gap_s=.1, recovered=False,
                  fitted=False, sphere=False, velocity_m_s=ZERO, imm_velocity_m_s=ZERO,
                  position_var_m2=UNIT * .01, velocity_var_m2_s2=UNIT, offset_m=ZERO,
                  extent_m=UNIT, ray_m=UNIT)


class QualityTests(unittest.TestCase):
    def test_alignment(self):
        """@brief 时间窗按编号对齐，错误质量不得污染时轴，长遮挡不复用旧位置。"""
        window = QualityWindow(Tracking().max_gap_s)
        for invalid in ({}, {KEY: replace(SAMPLE, brake_probability=.8)},
                        {KEY: replace(SAMPLE, velocity_var_m2_s2=-UNIT)}):
            with self.assertRaises(ValueError):
                window.push(TICK_NS, {KEY: ZERO}, invalid)
        window.push(TICK_NS, {KEY: ZERO}, {KEY: SAMPLE})
        window.push(2 * TICK_NS, {}, {})
        batch = window.push(3 * TICK_NS, {KEY: UNIT}, {KEY: SAMPLE})
        self.assertEqual(batch[..., SEEN].sum(), 2)
        np.testing.assert_allclose(batch[..., POSITION].sum(axis=(0, 1)), -UNIT)
        resumed = window.push(NS_PER_S, {KEY: UNIT}, {KEY: replace(SAMPLE, recovered=True)})
        self.assertEqual(resumed[..., SEEN].sum(), 1)

    def test_physics(self):
        """@brief 提高当前观测方差应改变两点运动拟合，单点零速度可稳定求解。"""
        window = QualityWindow(Tracking().max_gap_s)
        first = window.push(TICK_NS, {KEY: ZERO}, {KEY: SAMPLE})
        baseline, _ = physics(torch.from_numpy(first))
        self.assertFalse(baseline.any())
        mixed = window.push(2 * TICK_NS, {KEY: UNIT}, {KEY: SAMPLE})
        perturbed = QualityWindow(Tracking().max_gap_s)
        perturbed.push(TICK_NS, {KEY: ZERO}, {KEY: SAMPLE})
        noisy = perturbed.push(2 * TICK_NS, {KEY: UNIT}, {KEY: replace(SAMPLE, position_var_m2=UNIT)})
        clean, _ = physics(torch.from_numpy(mixed))
        degraded, _ = physics(torch.from_numpy(noisy))
        previous_m = torch.as_tensor(ZERO - UNIT)
        self.assertLess((degraded - previous_m).norm(), (clean - previous_m).norm())

    def test_intervals(self):
        """@brief 逐步半径应为正，两种设备使用同一校准尺度且平移不改变位移。"""
        results = []
        for device in (["cpu", "cuda"] if torch.cuda.is_available() else ["cpu"]):
            model = load_quality(WEIGHTS).to(device)
            stream = QualityStream(Tracking(), Forecast("cv"), device, model, True, False)
            result = stream.update_quality(TICK_NS, {KEY: UNIT}, {KEY: SAMPLE})[KEY]
            self.assertTrue(result.isValid())
            self.assertEqual(result.radius90_m.shape, (HORIZON,))
            results.append(result.radius90_m)
            stream = QualityStream(Tracking(), Forecast("cv"), device, model, True, False)
            moved = stream.update_quality(TICK_NS, {KEY: ZERO}, {KEY: SAMPLE})[KEY]
            np.testing.assert_allclose(result.future_m - UNIT, moved.future_m, atol=1e-6)
        np.testing.assert_allclose(results[0], results[LATEST], atol=DEVICE_TOLERANCE_M)

    def test_rejection(self):
        """@brief 拒绝当前低质量观测时同时撤销该身份的外推，禁止回灌或沿用。"""
        model = load_quality(WEIGHTS)
        stream = QualityStream(Tracking(), Forecast("cv"), "cpu", model, True, True)
        model.threshold.fill_(-100.)
        for tick in (1, 2):
            stream.update_quality(tick * TICK_NS, {KEY: UNIT}, {KEY: SAMPLE})
        self.assertIn(KEY, stream.cache)
        model.threshold.fill_(100.)
        self.assertFalse(stream.update_quality(3 * TICK_NS, {KEY: UNIT}, {KEY: SAMPLE}))
        self.assertFalse(stream.coasts)
        stream.update_quality(4 * TICK_NS, {}, {})
        self.assertFalse(stream.coasts)

    def test_center(self):
        """@brief 两级筛选各自生效，校正有界且不能重复叠加到未来轨迹。"""
        network = load_quality(WEIGHTS)
        center = load_center(WEIGHTS.with_name("center.pt"))
        network.threshold.fill_(-100.)
        center.threshold.fill_(-100.)
        stream = QualityStream(Tracking(), Forecast("cv"), "cpu", network, True, True, center)
        reference = QualityStream(Tracking(), Forecast("cv"), "cpu", network, True, True)
        adjusted = stream.update_quality(TICK_NS, {KEY: UNIT}, {KEY: SAMPLE})[KEY]
        raw = reference.update_quality(TICK_NS, {KEY: UNIT}, {KEY: SAMPLE})[KEY]
        np.testing.assert_allclose(raw.future_m, adjusted.future_m)
        self.assertLessEqual(np.linalg.norm(stream.positions[KEY] - UNIT), MAX_SHIFT_M + DEVICE_TOLERANCE_M)
        center.threshold.fill_(100.)
        self.assertFalse(stream.update_quality(2 * TICK_NS, {KEY: UNIT}, {KEY: SAMPLE}))
