"""原始点云前端的静态参考、解析曲面、时钟和遮挡契约。"""
from dataclasses import replace
import unittest

import numpy as np
import torch

from perdictor.core.model import SENSOR_STEP_S, XYZ
from perdictor.core.tracking import NS_PER_S
from perdictor.frontend.detector import Detector, ViewChanged
from perdictor.frontend.geometry import estimate
from perdictor.frontend.tracks import Tracks
from perdictor.frontend.types import Detection, Settings, X, Z

STEP_NS = round(NS_PER_S * SENSOR_STEP_S)
RADIUS_M = .32
CENTER_M = np.array([3., 1., 2.])
SENSOR_M = np.array([0., 0., 2.])
SUPPORT = 18


def arc(sphere: bool) -> np.ndarray:
    """@brief 构造仅单侧可见的半圆柱和半球表面。
    @param sphere 真时以不同纬度截取球面。
    @return 世界系 XYZ 原始点（米），不包含中心。
    """
    azimuth = np.linspace(-1., 1., SUPPORT)
    samples = []
    for latitude in np.linspace(-1., 1., SUPPORT):
        radius_m = RADIUS_M * np.cos(latitude) if sphere else RADIUS_M
        height_m = RADIUS_M * np.sin(latitude) if sphere else latitude
        for angle in azimuth:
            samples.append([-radius_m * np.cos(angle), radius_m * np.sin(angle), height_m])
    return CENTER_M + np.asarray(samples)


class FrontendTests(unittest.TestCase):
    def setUp(self):
        """@brief 建立可复用的单帧静态标定夹具。"""
        self.cfg = Settings(background_frames=1)
        self.static = np.array([[6., 0., 2.], [6., .2, 2.]])
        self.empty = np.empty((0, XYZ))

    def test_reference_and_stopped_target(self):
        """@brief 空帧不能校准，校准后停顿也必须由当前表面支撑，长间隔重置。"""
        tracker = Detector(self.cfg, "cpu")
        self.assertFalse(tracker.update(STEP_NS, self.empty, SENSOR_M))
        self.assertEqual(tracker.surface.count, 0)
        self.assertFalse(tracker.update(2 * STEP_NS, self.static, SENSOR_M))
        self.assertFalse(tracker.update(3 * STEP_NS, self.static + .01, SENSOR_M))
        scan = np.vstack((self.static, arc(True)))
        for index in range(4, 14):
            positions = tracker.update(index * STEP_NS, scan, SENSOR_M)
            self.assertEqual(list(positions), [1])
            np.testing.assert_allclose(positions[1], CENTER_M, atol=1e-5)
        self.assertFalse(tracker.update(14 * STEP_NS, self.static, SENSOR_M))
        self.assertFalse(tracker.update(4 * NS_PER_S, scan, SENSOR_M))
        self.assertFalse(tracker.tracks.active)

    def test_geometry(self):
        """@brief 验证曲面反求和退化平面的厚度补偿，不从标签传入拟合类别。"""
        sphere = arc(True)
        cylinder = arc(False)
        plane = cylinder.copy()
        plane[:, X] = CENTER_M[X] - self.cfg.half_depth_m
        for device in (["cpu", "cuda"] if torch.cuda.is_available() else ["cpu"]):
            outputs = estimate([sphere, cylinder, plane], SENSOR_M, self.cfg, device)
            self.assertEqual([item.fitted for item in outputs], [True, True, False])
            self.assertEqual([item.sphere for item in outputs], [True, False, False])
            for item in outputs:
                np.testing.assert_allclose(item.center_m, CENTER_M, atol=1e-5)
            centroid, = estimate([sphere], SENSOR_M, replace(self.cfg, use_geometry=False), device)
            self.assertGreater(np.linalg.norm(centroid.center_m - CENTER_M), .1)

    def test_weak_and_expiry(self):
        """@brief 弱回波只能续跟，短时缺测不输出，超过门限重新编号。"""
        tracker = Tracks(self.cfg)
        strong = Detection(arc(False), CENTER_M, True)
        weak = Detection(strong.points_m[:1], CENTER_M, False)
        self.assertFalse(tracker.update(STEP_NS, [weak]))
        self.assertEqual(list(tracker.update(2 * STEP_NS, [strong])), [1])
        self.assertFalse(tracker.update(3 * STEP_NS, []))
        self.assertEqual(list(tracker.update(4 * STEP_NS, [weak])), [1])
        expiry = 4 * STEP_NS + round(self.cfg.max_gap_s * NS_PER_S)
        self.assertFalse(tracker.update(expiry + 1, [weak]))
        self.assertEqual(list(tracker.update(expiry + 2, [strong])), [2])

    def test_fusion(self):
        """@brief 上半段回波缺失时，已对齐的历史高度应改善短窗中心。"""
        whole = arc(False)
        partial = whole[whole[:, Z] < CENTER_M[Z]]
        errors = {}
        for enabled in (True, False):
            cfg = replace(self.cfg, use_fusion=enabled)
            tracker = Tracks(cfg)
            tracker.update(STEP_NS, estimate([whole], SENSOR_M, cfg, "cpu"))
            result = tracker.update(2 * STEP_NS, estimate([partial], SENSOR_M, cfg, "cpu"))
            errors[enabled] = abs(result[1][Z] - CENTER_M[Z])
        self.assertLess(errors[True], errors[False])

    def test_reference_view(self):
        """@brief 传感器离开初始标定点后拒绝输出，不能把新暴露的静态区域当作目标。"""
        detector = Detector(self.cfg, "cpu")
        detector.update(STEP_NS, self.static, SENSOR_M)
        moved = SENSOR_M.copy()
        moved[X] += 2 * self.cfg.max_origin_shift_m
        with self.assertRaises(ViewChanged):
            detector.update(2 * STEP_NS, arc(True), moved)
        self.assertEqual(detector.last_ns, STEP_NS)
        self.assertFalse(detector.tracks.active)

    def test_invalid(self):
        """@brief 拒绝超大栅格、非法类型、非有限读数和非单调时间。"""
        self.assertFalse(Settings(cell_m=.001).isValid())
        self.assertFalse(Settings(use_geometry=1).isValid())
        self.assertFalse(Settings(max_gap_s=2.).isValid())
        detector = Detector(self.cfg, "cpu")
        detector.update(STEP_NS, self.static, SENSOR_M)
        with self.assertRaises(ValueError):
            detector.update(STEP_NS, self.static, SENSOR_M)
        with self.assertRaises(ValueError):
            detector.update(2 * STEP_NS, np.full_like(self.static, np.inf), SENSOR_M)
        self.assertEqual(detector.last_ns, STEP_NS)
