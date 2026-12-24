"""验证遮挡时间、局部搜索的实测约束和远近目标门限。"""
from dataclasses import replace
import unittest

import numpy as np
import torch

from perdictor.core.model import SENSOR_STEP_S
from perdictor.core.tracking import NS_PER_S
from perdictor.frontend.recovery import Recovery, RecoveryDetector, RecoveryTracks
from perdictor.frontend.temporal import PatchNet
from perdictor.frontend.types import Settings, XYZ
from perdictor.frontend.visibility import Visibility

TICK_NS = round(NS_PER_S * SENSOR_STEP_S)
ORIGIN = torch.zeros(XYZ)
POINTS = torch.tensor([[4., -.1, 0.], [4., 0., 0.], [4., .1, 0.], [4., .15, 0.]])
HIGH = torch.ones(len(POINTS))
LOW = HIGH * .4


class RecoveryTests(unittest.TestCase):
    def setUp(self):
        """@brief 独立创建带相同起点的追踪器，时间只从测量推进。"""
        self.cfg = Settings()
        self.policy = Recovery()
        self.tracker = RecoveryTracks(self.cfg, self.policy)

    def test_range(self):
        """@brief 远处三点可起跟，近处或关闭距离自适应时仍须四点。"""
        self.assertEqual(self.tracker.threshold(1.), self.cfg.birth_points)
        self.assertEqual(self.tracker.threshold(6.), self.policy.min_birth)
        fixed = RecoveryTracks(self.cfg, replace(self.policy, adaptive=False))
        self.assertEqual(fixed.threshold(6.), self.cfg.birth_points)

    def test_search(self):
        """@brief 低分点只允许在运动先验附近续跟，空帧与远方低分点无输出。"""
        step = self.tracker.recover
        self.assertFalse(step(TICK_NS, POINTS, ORIGIN, LOW))
        self.assertEqual(list(step(2 * TICK_NS, POINTS, ORIGIN, HIGH)), [1])
        self.assertEqual(list(step(3 * TICK_NS, POINTS, ORIGIN, LOW)), [1])
        self.assertFalse(step(4 * TICK_NS, POINTS * 2, ORIGIN, LOW))
        self.assertFalse(step(5 * TICK_NS, POINTS[:0], ORIGIN, LOW[:0]))
        self.assertEqual(self.tracker.active[1].stamp_ns, 3 * TICK_NS)

    def test_occlusion(self):
        """@brief 更近遮挡可跨常规寿命保号，无证据和超时后重现都须换号。"""
        first_ns = 2 * TICK_NS
        ordinary_ns = round(self.cfg.max_gap_s * NS_PER_S)
        extended_ns = round(self.policy.occluded_s * NS_PER_S)
        for scale, gap_ns, identity in ((.5, ordinary_ns + TICK_NS, 1), (2., ordinary_ns + TICK_NS, 2),
                                       (.5, extended_ns + TICK_NS, 2)):
            tracks = RecoveryTracks(self.cfg, self.policy)
            for stamp in (TICK_NS, first_ns):
                tracks.recover(stamp, POINTS, ORIGIN, HIGH)
            for offset in range(TICK_NS, gap_ns, TICK_NS):
                measured = tracks.recover(first_ns + offset, POINTS * scale, ORIGIN, HIGH * 0)
                self.assertFalse(measured)
            recovered = tracks.recover(first_ns + gap_ns, POINTS, ORIGIN, HIGH)
            self.assertEqual(list(recovered), [identity])
            self.assertFalse(tracks.blocked)

    def test_dormant_weak(self):
        """@brief 休眠目标不能被偶然近邻的单点重新激活。"""
        step = self.tracker.recover
        step(TICK_NS, POINTS, ORIGIN, HIGH)
        step(2 * TICK_NS, POINTS, ORIGIN, HIGH)
        step(3 * TICK_NS, POINTS / 2, ORIGIN, HIGH * 0)
        self.assertFalse(step(2 * NS_PER_S, POINTS[:1], ORIGIN, HIGH[:1]))

    def test_invalid(self):
        """@brief 配置和时钟校验失败时不推进扫描历史。"""
        self.assertFalse(Recovery(local_score=1.).isValid())
        self.assertFalse(Recovery(occlusion=1).isValid())
        detector = RecoveryDetector(self.cfg, Visibility(), self.policy, PatchNet(), "cpu")
        detector.update(TICK_NS, POINTS.numpy(), ORIGIN.numpy())
        with self.assertRaises(ValueError):
            detector.update(TICK_NS, POINTS.numpy(), ORIGIN.numpy())
        with self.assertRaises(ValueError):
            detector.update(2 * TICK_NS, POINTS.numpy(), np.full(XYZ, np.nan))
        self.assertEqual(detector.ring.count, 1)
