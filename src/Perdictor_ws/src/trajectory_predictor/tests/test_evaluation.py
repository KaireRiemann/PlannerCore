"""预测评估的匹配和分母回归。"""
import unittest

import numpy as np

from perdictor.core.model import HORIZON, XYZ
from perdictor.simulation.evaluation import assess, match, summary, visible_match
from perdictor.simulation.scene import LENGTH


class EvaluationTests(unittest.TestCase):
    def setUp(self):
        """@brief 构造两个门限边缘重叠的目标和有限真值序列。"""
        self.origin = np.zeros(XYZ)
        self.objects = [dict(id=key, centers=np.tile(self.origin + offset, (LENGTH, 1)), shape="box",
                             motion="cross", half=np.full(XYZ, .5)) for key, offset in [(1, 0.), (2, .8)]]
        self.row = dict(frame=0, echoes={"1": 3, "2": 0})

    def test_assignment(self):
        """@brief 同一候选不得用于两个真值，分配时优先保留可行边数量。"""
        shared = dict(id=7, center=self.origin + .3)
        unique = dict(id=8, center=self.origin - .5)
        outside = dict(id=9, center=self.origin + 3.)
        matched = match(self.objects, self.row["frame"], [shared, unique, outside])
        self.assertEqual({key: item["id"] for key, item in matched.items()}, {1: 8, 2: 7})
        self.assertEqual(len(match(self.objects, self.row["frame"], [shared])), 1)

    def test_denominator(self):
        """@brief 仅观测匹配贡献误差，但桥接帧仍保留在全量成功率的分母。"""
        body, _ = self.objects
        measured = dict(id=7, count=4, center=self.origin, future=np.zeros((HORIZON, XYZ)))
        previous = {}
        seen = assess(body, self.row, measured, previous, {})
        missing = assess(body, self.row, None, previous, {7: self.origin})
        result = summary([seen, missing])
        self.assertEqual(result["within_rate"], [.5] * HORIZON)
        self.assertEqual(result["bridged"], 1)
        self.assertEqual(result["matched"], 1)
        self.assertNotIn("ade_m", summary([missing]))
        measured["id"] += 1
        self.assertTrue(assess(body, self.row, measured, previous, {}).switched)

    def test_echo_gate(self):
        """@brief 纯几何近邻不能令零回波目标获得匹配。"""
        self.row["mapping"] = dict(observed=[dict(id=7, center=self.origin + .8)])
        self.assertFalse(visible_match(self.objects, self.row))
        self.row["echoes"]["2"] = 1
        self.assertEqual(set(visible_match(self.objects, self.row)), {2})
