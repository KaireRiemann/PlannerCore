"""逐点分类器在两种设备上的结构与因果编码回归。"""
from pathlib import Path
import unittest

import numpy as np
import torch

from perdictor.core.tracking import NS_PER_S
from perdictor.frontend.temporal import TEMPORAL_WIDTH, encode_patch
from perdictor.frontend.visibility import DepthRing, Visibility
from perdictor.io.checkpoint import load_patch

WEIGHTS = Path(__file__).resolve().parents[1] / "weights/temporal_patch.pt"
SCAN = np.array([[2., .1, 0.], [2., .2, 0.], [2., .35, 0.]])
ORIGIN = np.zeros(3)


class TemporalTests(unittest.TestCase):
    def test_causality(self):
        """@brief 首帧不能给自身投票，深度历史失效后不输出陈旧时序特征。"""
        ring = DepthRing(Visibility(), "cpu")
        first = encode_patch(ring, NS_PER_S, SCAN, ORIGIN)
        self.assertFalse(first[:, :TEMPORAL_WIDTH].any())
        second = encode_patch(ring, 2 * NS_PER_S, SCAN, ORIGIN)
        self.assertTrue(second[:, :TEMPORAL_WIDTH].any())
        expired = encode_patch(ring, 6 * NS_PER_S, SCAN, ORIGIN)
        torch.testing.assert_close(first, expired)

    def test_sparse(self):
        """@brief 孤点缺失邻居时模型输出有限，CPU 与可用 CUDA 设备一致。"""
        results = []
        for device in (["cpu", "cuda"] if torch.cuda.is_available() else ["cpu"]):
            ring = DepthRing(Visibility(), device)
            encoded = encode_patch(ring, NS_PER_S, SCAN[:1], ORIGIN)
            scores = load_patch(WEIGHTS).to(device)(encoded)
            self.assertTrue(torch.isfinite(scores).all())
            results.append(scores.cpu())
        torch.testing.assert_close(results[0], results[-1])
