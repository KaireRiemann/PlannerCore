"""多假设点云累积的时间与证据边界。"""
import unittest

import torch

from perdictor.core.tracking import NS_PER_S
from perdictor.frontend.accumulation import Accumulator, SparseNet, HORIZON_S
from perdictor.frontend.types import XYZ

START_NS = NS_PER_S
TICK_NS = NS_PER_S // 10
POINT = torch.tensor([[3., 0., 0.]])
ORIGIN = torch.zeros(XYZ)
LIMIT_M = 10.


class AccumulationTests(unittest.TestCase):
    def test_motion(self):
        """@brief 连续运动点经正确速度补偿后每帧最多一票，当前帧不自投。"""
        history = Accumulator("cpu", LIMIT_M)
        velocity_m_s = torch.tensor([[1., 0., 0.]])
        for step in range(3):
            current = POINT + step * velocity_m_s * TICK_NS / NS_PER_S
            stamp_ns = START_NS + step * TICK_NS
            stationary, best, _ = history.align(current, stamp_ns).unbind(dim=1)
            self.assertAlmostEqual(float(best), step, places=3)
            self.assertLessEqual(float(stationary), float(best))
            history.encode(stamp_ns, current.repeat(2, 1), ORIGIN, torch.ones(2))
        self.assertLess(float(stationary), float(best))

    def test_empty_and_expired(self):
        """@brief 无候选时不得生成虚假观测，过期扫描不支持新点。"""
        history = Accumulator("cpu", LIMIT_M)
        history.encode(START_NS, POINT, ORIGIN, torch.ones(1))
        with self.assertRaises(ValueError):
            history.encode(START_NS, POINT, ORIGIN, torch.ones(1))
        stamp_ns = START_NS + round(HORIZON_S * NS_PER_S) + TICK_NS
        rows, encoded = history.encode(stamp_ns, POINT, ORIGIN, torch.zeros(1))
        self.assertEqual(len(rows), 0)
        self.assertEqual(len(SparseNet()(encoded)), 0)
        self.assertTrue(all(scan.isValid() for scan in history.history))
        self.assertFalse(history.align(POINT, stamp_ns + TICK_NS).any())
