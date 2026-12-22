import unittest
from pathlib import Path

import numpy as np
import torch

from perdictor.core.model import HISTORY, HORIZON, XYZ, History, SENSOR_STEP_S, encode
from perdictor.io.checkpoint import load_model
from perdictor.io.pedestrians import FRAME, FRAME_STRIDE, NORTH, WINDOW, windows
from perdictor.training.experiment import predict

WEIGHTS = Path(__file__).resolve().parents[1] / "weights"


class ModelTests(unittest.TestCase):
    def setUp(self):
        """@brief 合成非等间隔三维直线，所有目标的末观测相对时刻均为零。"""
        intervals = torch.linspace(0.06, 0.15, HISTORY)
        times = intervals.cumsum(0)
        self.times = (times - times[-1]).unsqueeze(0)
        self.velocity = torch.tensor([1.5, -2., 0.5])
        self.points = self.times.unsqueeze(-1) * self.velocity
        self.seen = torch.ones_like(self.times, dtype=torch.bool)

    def test_motion(self):
        """@brief 缺失槽的任意位置不能影响匀速外推。"""
        self.seen[:, ::2] = False
        self.points[~self.seen] = 1000.
        batch = encode(History(self.points, self.times, self.seen), SENSOR_STEP_S)
        future_s = torch.arange(1, HORIZON + 1) * SENSOR_STEP_S
        expected = future_s.reshape(1, HORIZON, 1) * self.velocity
        torch.testing.assert_close(batch.baseline_m, expected)

    def test_invalid(self):
        """@brief 时间倒退、缺锚和单一有效观测必须拒绝。"""
        self.assertFalse(History(self.points, -self.times, self.seen).isValid())
        self.seen[:, -1] = False
        self.assertFalse(History(self.points, self.times, self.seen).isValid())
        self.assertFalse(History(self.points, self.times, ~self.seen).isValid())

    def test_contract(self):
        """@brief 在线权重可独立加载，拒绝错配的预测步长和模型。"""
        for mode in ("direct", "residual", "adaptive"):
            model = load_model(WEIGHTS / f"synthetic_{mode}.pt", mode, SENSOR_STEP_S)
            original = encode(History(self.points, self.times, self.seen), SENSOR_STEP_S)
            shifted = encode(History(self.points + 2, self.times, self.seen), SENSOR_STEP_S)
            torch.testing.assert_close(predict(model, shifted), predict(model, original) + 2)
            with self.assertRaises(ValueError):
                load_model(WEIGHTS / f"eth_{mode}.pt", mode, SENSOR_STEP_S)
        with self.assertRaises(ValueError):
            load_model(WEIGHTS / "synthetic_direct.pt", "residual", SENSOR_STEP_S)

    def test_adaptive(self):
        """@brief 检查门控模型与冻结骨干的一致性及逐步凸组合约束。"""
        models = {name: load_model(WEIGHTS / f"synthetic_{name}.pt", name, SENSOR_STEP_S)
                  for name in ("residual", "adaptive")}
        batch = encode(History(self.points, self.times, self.seen), SENSOR_STEP_S)
        adaptive = models["adaptive"]
        for key, value in models["residual"].state_dict().items():
            torch.testing.assert_close(adaptive.state_dict()[key], value)
        correction = predict(models["residual"], batch) - batch.baseline_m
        weights = adaptive.mixing(batch.features, correction)
        self.assertTrue(((weights >= 0) & (weights <= 1)).all())
        self.assertEqual(weights.shape, (1, HORIZON, 1))
        torch.testing.assert_close(predict(adaptive, batch), batch.baseline_m + weights * correction)

    def test_no_gap_bridge(self):
        """@brief 行人原始帧号断裂时不得跨缺测拼接训练标签。"""
        table = np.zeros((WINDOW, NORTH + 1))
        table[:, FRAME] = np.arange(WINDOW) * FRAME_STRIDE
        self.assertEqual(windows(table).shape, (1, WINDOW, XYZ))
        table[-1, FRAME] += FRAME_STRIDE
        self.assertFalse(len(windows(table)))


if __name__ == "__main__":
    unittest.main()
