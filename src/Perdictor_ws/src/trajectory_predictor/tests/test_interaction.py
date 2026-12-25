"""交互运动后验与几何身份约束的独立回归。"""
from dataclasses import replace
from pathlib import Path
import unittest

import numpy as np
import torch

from perdictor.core.tracking import NS_PER_S
from perdictor.frontend.interaction import MemoryFilter, Profile
from perdictor.frontend.recovery import Recovery, RecoveryDetector, RecoveryTracks
from perdictor.frontend.types import Settings, Detection, XYZ
from perdictor.frontend.visibility import Visibility
from perdictor.io.checkpoint import load_patch, load_sparse

STEP_NS = NS_PER_S // 10
ORIGIN = np.zeros(XYZ)
CENTER = np.array([3., 0., 0.])
SURFACE = CENTER + np.vstack([np.eye(XYZ), -np.eye(XYZ)]) * .3
BODY = Detection(SURFACE, CENTER, True, True)
CONFIG = Settings()
STRATEGY = Recovery(accumulate=True, imm=True, reidentify=True)
WEIGHTS = Path(__file__).resolve().parents[1] / "weights"


class InteractionTests(unittest.TestCase):
    def test_mixing(self):
        """@brief 混合后的概率归一、协方差正定，静止与行进时后验可切换。"""
        track = MemoryFilter(BODY, STEP_NS, CONFIG, True)
        bank = track.bank
        prior = bank.weights.copy()
        for index in range(1, 21):
            offset = np.array([min(index, 10) * .2, 0., 0.])
            item = replace(BODY, center_m=CENTER + offset, points_m=SURFACE + offset)
            track.correct(item, (index + 1) * STEP_NS)
            self.assertAlmostEqual(bank.weights.sum(), 1.)
            self.assertTrue((bank.weights > 0).all())
            self.assertTrue((np.linalg.eigvalsh(bank.cov) > 0).all())
        self.assertFalse(np.allclose(prior, bank.weights))
        saved = bank.states.copy()
        bank.project(2.)
        np.testing.assert_array_equal(bank.states, saved)

    def test_geometry_reassociation(self):
        """@brief 同位置两种曲面在失联后依靠历史形状消歧，各观测只归属一个 ID。"""
        cylinder = replace(BODY, sphere=False)
        tracks = RecoveryTracks(CONFIG, STRATEGY)
        tracks.assign(STEP_NS, [BODY, cylinder], [])
        identities = list(tracks.active)
        pairs = tracks.associate(identities, [cylinder, BODY], NS_PER_S)
        self.assertEqual(list(pairs.values()), identities)
        self.assertEqual(list(pairs), list(reversed(range(len(identities)))))
        self.assertEqual(Profile(BODY).difference(replace(cylinder, points_m=SURFACE[:1]), CONFIG), 0.)

    def test_occluded_lifetime(self):
        """@brief 遮挡身份到期边界仍有效，逾期不能通过新观测复活，空帧不生成实测。"""
        origin = torch.tensor(ORIGIN)
        cloud = torch.tensor(SURFACE)
        scores = torch.ones(len(cloud))
        end_ns = 2 * STEP_NS + round(STRATEGY.standby_s * NS_PER_S)
        for stamp_ns in (end_ns, end_ns + 1):
            tracks = RecoveryTracks(CONFIG, STRATEGY)
            for tick in (STEP_NS, 2 * STEP_NS):
                previous = tracks.recover(tick, cloud, origin, scores, scores)
            for tick in range(3 * STEP_NS, end_ns, STEP_NS):
                self.assertFalse(tracks.recover(tick, cloud / 2, origin, scores * 0, scores * 0))
            current = tracks.recover(stamp_ns, cloud, origin, scores, scores)
            self.assertEqual(list(previous) == list(current), stamp_ns == end_ns)

    def test_reset(self):
        """@brief 跨传感器断流清除曲面、运动和历史点，CPU 与可用 CUDA 共同验证。"""
        for device in (["cpu", "cuda"] if torch.cuda.is_available() else ["cpu"]):
            detector = RecoveryDetector(CONFIG, Visibility(), STRATEGY,
                                        load_patch(WEIGHTS / "temporal_patch.pt"), device,
                                        load_sparse(WEIGHTS / "sparse.pt"))
            for tick in range(1, STRATEGY.warmup_frames + 2):
                detector.update(tick * STEP_NS, SURFACE, ORIGIN)
            reset_ns = tick * STEP_NS + round(CONFIG.reset_gap_s * NS_PER_S) + 1
            self.assertFalse(detector.update(reset_ns, SURFACE, ORIGIN))
            self.assertEqual(len(detector.window.history), 1)
            self.assertEqual(detector.ring.count, 1)
            self.assertFalse(detector.tracks.active)

    def test_configuration(self):
        """@brief 未加载权重、低高阈值倒置和缺失累积分数均不得静默回退。"""
        self.assertFalse(replace(STRATEGY, sparse_low=STRATEGY.sparse_high).isValid())
        with self.assertRaises(ValueError):
            RecoveryDetector(CONFIG, Visibility(), STRATEGY, load_patch(WEIGHTS / "temporal_patch.pt"), "cpu")
        tracks = RecoveryTracks(CONFIG, STRATEGY)
        with self.assertRaises(ValueError):
            tracks.recover(STEP_NS, torch.tensor(SURFACE), torch.tensor(ORIGIN), torch.ones(len(SURFACE)))
