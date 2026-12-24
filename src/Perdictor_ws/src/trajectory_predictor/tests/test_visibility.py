"""移动视点可见性、坐标平移、缓存淘汰和短期关联回归。"""
import unittest

import numpy as np
import torch

from perdictor.core.model import SENSOR_STEP_S
from perdictor.core.tracking import NS_PER_S
from perdictor.frontend.detector import Detector
from perdictor.frontend.endpoints import Endpoints
from perdictor.frontend.types import Settings, XYZ
from perdictor.frontend.visibility import DepthHistory, Visibility

STEP_NS = round(NS_PER_S * SENSOR_STEP_S)
DEVICES = ["cpu", "cuda"] if torch.cuda.is_available() else ["cpu"]
EMPTY = np.empty((0, XYZ))
RADIUS_M = 4.
CONFIG = Visibility(columns=180, cell_m=.1, frames=3, votes=2, horizon_s=.3)


class MobileTests(unittest.TestCase):
    def test_occlusion(self):
        """@brief 交替视点验证历史遮挡、无覆盖和单票均不构成当前运动证据。"""
        for device in DEVICES:
            history = DepthHistory(CONFIG, device, RADIUS_M)
            target = np.array([[2., 0., 0.]])
            origin = np.zeros(XYZ)
            for index in range(CONFIG.votes):
                origin = np.array([0., float(index), 0.])
                wall = origin + 2 * (target - origin)
                self.assertFalse(len(history.foreground((index + 1) * STEP_NS, wall, origin, EMPTY)))

            # 后方和未扫描方向均须排除，当前点不得参与自身历史判断。
            candidates = np.vstack([target, [0., 3., 0.], [3.9, 0., 0.]])
            points = history.foreground(3 * STEP_NS, candidates, origin, EMPTY)
            np.testing.assert_allclose(points, target)
            self.assertFalse(len(history.foreground(NS_PER_S, target, origin, EMPTY)))

    def test_nearest_and_wrap(self):
        """@brief 同像素取最近回波，负 X 两侧的小角度差也保留遮挡关系。"""
        for device in DEVICES:
            history = DepthHistory(CONFIG, device, RADIUS_M)
            origin = np.zeros(XYZ)
            wall = np.array([[-4., .001, 0.], [-1., .001, 0.]])
            for index in range(CONFIG.frames + 1):
                history.foreground((index + 1) * STEP_NS, wall, origin, EMPTY)
            hidden = np.array([[-2., -.001, 0.]])
            self.assertFalse(len(history.foreground(5 * STEP_NS, hidden, origin, EMPTY)))

    def test_rolling(self):
        """@brief 跨边界循环索引须淘汰移出区，重合部分保留有效期。"""
        cache = Endpoints(1., 1., "cpu")
        cache.move(np.zeros(XYZ))
        cells = torch.tensor([[-cache.half, 0, 0], [0, 0, 0]])
        cache.record(cells, STEP_NS)
        cache.move(np.array([1., 0., 0.]))
        self.assertEqual(cache.until_ns[cache.indices(cells)].tolist(), [0, STEP_NS])
        cache.move(np.full(XYZ, -cache.side))
        self.assertFalse(cache.until_ns.any())

    def test_tracking(self):
        """@brief 移动雷达下稀疏支持须跨帧确认，断帧不反馈，超时清除旧轨迹。"""
        cfg = Settings(extent_m=RADIUS_M)
        target = np.column_stack((np.full(cfg.birth_points, 2.), np.zeros(cfg.birth_points),
                                  np.linspace(-.1, .1, cfg.birth_points)))
        for device in DEVICES:
            tracker = Detector(cfg, device, CONFIG)
            for index in range(CONFIG.votes):
                origin = np.array([0., index * .2, 0.])
                wall = origin + 2 * (target - origin)
                self.assertFalse(tracker.update((index + 1) * STEP_NS, wall, origin))

            self.assertFalse(tracker.update(3 * STEP_NS, target, origin))
            self.assertEqual(list(tracker.update(4 * STEP_NS, target, origin)), [1])
            self.assertFalse(tracker.update(5 * STEP_NS, EMPTY, origin))
            self.assertFalse(tracker.update(2 * NS_PER_S, target, origin))
            self.assertFalse(tracker.tracks.active)

    def test_bounds(self):
        """@brief 无效的投票、分辨率、开关和容量在分配前拒绝。"""
        self.assertFalse(Visibility(frames=1).isValid())
        self.assertFalse(Visibility(columns=1).isValid())
        self.assertFalse(Visibility(use_consistency=1).isValid())
        self.assertFalse(Visibility(horizon_s=np.inf).isValid())
        with self.assertRaises(ValueError):
            Endpoints(RADIUS_M, .001, "cpu")
