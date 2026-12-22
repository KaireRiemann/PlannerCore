import unittest
from pathlib import Path

import numpy as np
import torch

from perdictor.core.model import HORIZON, SENSOR_STEP_S, XYZ
from perdictor.core.tracking import Associator, NS_PER_S, Tracking
from perdictor.io.checkpoint import load_model
from perdictor.runtime.stream import Stream

WEIGHTS = Path(__file__).resolve().parents[1] / "weights"
TICK_NS = round(SENSOR_STEP_S * NS_PER_S)
TARGET_ID = 12
OTHER_ID = 21


class StreamTests(unittest.TestCase):
    def setUp(self):
        """@brief 为每例创建独立 CPU 模型和一个负坐标目标。"""
        self.model = load_model(WEIGHTS / "synthetic_residual.pt", "residual", SENSOR_STEP_S)
        self.stream = Stream(Tracking(), self.model, "cpu")
        self.origin = np.array([-2., -1., 0.])

    def test_irregular(self):
        """@brief 验证补齐、缺帧、乱序、多个目标及同编号过期重启。"""
        first = self.stream.update(TICK_NS, {TARGET_ID: self.origin})
        self.assertEqual(first[TARGET_ID].method, "hold")
        with self.assertRaises(ValueError):
            self.stream.update(TICK_NS, {})
        self.assertFalse(self.stream.update(2 * TICK_NS, {}))

        # 空帧不能补原地静止；只有可见目标参与当前输出。
        position = self.origin + 2 * SENSOR_STEP_S
        pair = self.stream.update(3 * TICK_NS, {OTHER_ID: self.origin, TARGET_ID: position})
        self.assertEqual(pair[OTHER_ID].method, "hold")
        self.assertEqual(pair[TARGET_ID].method, "cv")
        np.testing.assert_allclose(pair[TARGET_ID].future_m[-1], position + HORIZON * SENSOR_STEP_S,
                                   atol=1e-5)
        restart = self.stream.update(2 * NS_PER_S, {TARGET_ID: self.origin})
        self.assertEqual(restart[TARGET_ID].observations, 1)

    def test_inference(self):
        """@brief 验证实际网络参与在线推理，以及单条异常时回退。"""
        supports = Tracking().network_observations
        for step in range(1, supports + 1):
            response = self.stream.update(step * TICK_NS, {TARGET_ID: self.origin})
        self.assertEqual(response[TARGET_ID].method, "residual")
        self.assertTrue(response[TARGET_ID].isValid())

        # 注入失效权重模拟单次推理溢出，不允许输出非有限坐标。
        with torch.no_grad():
            self.model.head.bias.fill_(float("inf"))
        response = self.stream.update((supports + 1) * TICK_NS, {TARGET_ID: self.origin})
        self.assertEqual(response[TARGET_ID].method, "cv")
        self.assertTrue(response[TARGET_ID].isValid())

    def test_association(self):
        """@brief 两个目标交换输入顺序后保持编号，远距离跳变分配新编号。"""
        tracker = Associator(Tracking())
        centers = np.stack([self.origin, -self.origin])
        first = tracker.assign(TICK_NS, centers)
        second = tracker.assign(2 * TICK_NS, centers[::-1])
        for target_id, position in first.items():
            np.testing.assert_array_equal(second[target_id], position)
        third = tracker.assign(3 * TICK_NS, centers * 10)
        self.assertFalse(set(first) & set(third))

    def test_clear(self):
        """@brief 旧自由票和本帧穿越不能启动目标，足够多近期独立票才可启动。"""
        config = Tracking(minimum_clear=2)
        tracker = Associator(config)
        empty = np.empty((0, XYZ))
        cells = self.origin + np.eye(XYZ) * config.resolution_m
        tracker.update(TICK_NS, empty, cells)
        self.assertFalse(tracker.update(2 * TICK_NS, cells, cells))
        self.assertFalse(tracker.update(NS_PER_S, empty, cells))
        tracker.update(NS_PER_S + TICK_NS, empty, cells)
        self.assertEqual(len(tracker.update(NS_PER_S + 2 * TICK_NS, cells, empty)), 1)

    def test_background(self):
        """@brief 曾观测到的相邻静态表面应否决候选，即使后续有穿越票。"""
        config = Tracking(minimum_clear=2)
        tracker = Associator(config)
        empty = np.empty((0, XYZ))
        cells = self.origin + np.eye(XYZ) * config.resolution_m
        adjacent = cells + np.array([0., config.resolution_m, 0.])
        tracker.update(TICK_NS, adjacent, empty)
        tracker.update(2 * TICK_NS, empty, cells)
        tracker.update(3 * TICK_NS, empty, cells)
        self.assertFalse(tracker.update(4 * TICK_NS, cells, empty))

    def test_coast(self):
        """@brief 检查不规则时间插值、外推互斥、无反馈、过期和重现。"""
        self.stream.update(TICK_NS, {TARGET_ID: self.origin})
        self.stream.update(2 * TICK_NS, {})
        self.assertFalse(self.stream.coasts)
        position = self.origin + 2 * SENSOR_STEP_S
        self.stream.update(3 * TICK_NS, {TARGET_ID: position})

        # 插值不会增加真实观测数，下一次测量立即取代外推。
        self.assertFalse(self.stream.update(3 * TICK_NS + TICK_NS // 2, {}))
        estimate = self.stream.coasts[TARGET_ID]
        self.assertEqual(estimate.observed_ns, 3 * TICK_NS)
        np.testing.assert_allclose(estimate.estimated_m, position + SENSOR_STEP_S / 2, atol=1e-6)
        actual = self.stream.update(4 * TICK_NS, {TARGET_ID: position + SENSOR_STEP_S})
        self.assertFalse(self.stream.coasts)
        self.assertEqual(actual[TARGET_ID].observations, 3)

        # 允许在截止时刻输出，超出一个纳秒也不能续期。
        deadline_ns = 4 * TICK_NS + round(self.stream.config.max_gap_s * NS_PER_S)
        self.stream.update(deadline_ns, {})
        self.assertIn(TARGET_ID, self.stream.coasts)
        self.stream.update(deadline_ns + 1, {})
        self.assertFalse(self.stream.coasts)

    def test_crossing(self):
        """@brief 两个独立中心交叉时按运动方向保持 ID，弱回波不得单独起跟。"""
        tracker = Associator(Tracking())
        empty = np.empty((0, XYZ))
        offset = np.array([0., 0.25, 0.])
        self.assertFalse(tracker.assign(TICK_NS, empty, self.origin[None, :]))
        # 两个中心的枚举顺序按位置排列，在穿越时恰好互换。
        for frame, scale in enumerate((-1.5, -0.5, 0.5, 1.5), start=2):
            centers = np.stack((self.origin - abs(scale) * offset, self.origin + abs(scale) * offset))
            current = tracker.assign(frame * TICK_NS, centers)
            np.testing.assert_allclose(current[1], self.origin + scale * offset)
            np.testing.assert_allclose(current[2], self.origin - scale * offset)
        recovered = tracker.assign(6 * TICK_NS, empty, (self.origin + 2.5 * offset)[None, :])
        self.assertEqual(list(recovered), [1])

    def test_settings(self):
        """@brief 帧数、门限和不可解析的单位参数应在启动时拒绝。"""
        self.assertFalse(Tracking(minimum_clear=0).isValid())
        self.assertFalse(Tracking(resolution_m=float("inf")).isValid())
        self.assertFalse(Tracking(max_gap_s="1").isValid())


if __name__ == "__main__":
    unittest.main()
