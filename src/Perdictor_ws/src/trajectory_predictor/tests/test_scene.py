"""解析求交、随机过程与遮挡的独立回归。"""
import unittest
from itertools import product

import numpy as np

from perdictor.simulation.rays import arena, render, ROOM_HALF_M
from perdictor.simulation.scene import (
    BALANCED_RUNS, LANES_M, LENGTH, MOTIONS, ORIGIN_M, SHAPES, WANDER_LIMIT_M,
    X, Y, Z, XYZ, Obstacle, generate,
)

SEED = 2301
RADIUS_M = .5


def body(shape: str, depth_m: int) -> Obstacle:
    """@brief 构造静止几何体，沿世界 X 正向与雷达等高。
    @param shape 三种合法几何体之一。
    @param depth_m 目标深度（米），同时作为测试 ID。
    @return 覆盖整个测试时域的真值。
    """
    centers = np.tile(ORIGIN_M, (LENGTH, 1))
    centers[:, X] += depth_m
    return Obstacle(depth_m, shape, "cross", np.full(XYZ, RADIUS_M), centers)


class SceneTests(unittest.TestCase):
    def test_first_return(self):
        """@brief 每束只取最近表面，目标次序、零长度射线和目标后的背景均不能造点。"""
        rays = np.array([[6., 0., 0.], [0., 0., 1.], [1., 0., 0.], [0., 0., 0.]])
        expected = rays.copy()
        expected[0, X] = 2 - RADIUS_M
        for shape in SHAPES:
            objects = [body(shape, 2), body(shape, 4)]
            for order in (objects, objects[::-1]):
                hits = render(ORIGIN_M + rays, order, 0)
                self.assertEqual(hits.counts, {2: 1, 4: 0})
                np.testing.assert_allclose(hits.points_m, ORIGIN_M + expected)

    def test_geometry(self):
        """@brief 斜入射区分球体、圆柱和箱角，检查从上方射入的柱体端盖。"""
        diagonal = ORIGIN_M + np.array([[4., .95, .95]])
        for shape, expected in {"sphere": 0, "box": 1, "cylinder": 1}.items():
            self.assertEqual(render(diagonal, [body(shape, 2)], 0).counts[2], expected)
        cylinder = body("cylinder", 2)
        cylinder.centers_m[:, Z] -= 1.
        top = render(ORIGIN_M + np.array([[4., 0., -1.]]), [cylinder], 0)
        np.testing.assert_allclose(top.points_m, [[2., 0., 1.5]])

    def test_schedule(self):
        """@brief 验证随机流可重放、各组合平衡、通道不相交且整个轨迹都在室内。"""
        combinations = set()
        for episode in range(BALANCED_RUNS):
            objects = generate(SEED, episode)
            for lane, item, repeated in zip(LANES_M, objects, generate(SEED, episode)):
                combinations.add((lane, item.shape, item.motion))
                np.testing.assert_array_equal(item.centers_m, repeated.centers_m)
                envelope = np.abs(item.centers_m - ORIGIN_M) + item.half_m
                self.assertTrue((envelope < ROOM_HALF_M).all())
                if item.motion == "wander":
                    self.assertLessEqual(abs(item.centers_m[:, Y]).max(), WANDER_LIMIT_M)
            for left, right in zip(objects, objects[1:]):
                clearance = right.centers_m[:, X] - left.centers_m[:, X]
                self.assertTrue((clearance > left.half_m[X] + right.half_m[X]).all())
        self.assertEqual(combinations, set(product(LANES_M, SHAPES, MOTIONS)))

    def test_arena(self):
        """@brief 室内背景每束射线必须到达且不越过最近的墙面。"""
        normalized = np.abs(arena(0) - ORIGIN_M) / ROOM_HALF_M
        np.testing.assert_allclose(normalized.max(axis=1), 1.)

    def test_flight(self):
        """@brief 移动光心改变首交，旋转后的通道与轨迹保持刚体几何。"""
        from perdictor.simulation.flight import airborne, beside_route
        view = airborne(1)
        scan = arena(1, view.origin_m, view.yaw_rad)
        ratio = np.abs(scan - ORIGIN_M) / ROOM_HALF_M
        np.testing.assert_allclose(ratio.max(axis=1), 1.)
        sensor = ORIGIN_M + [1., 0., 0.]
        target = body("sphere", 2)
        endpoint = np.array([sensor + [4., 0., 0.]])
        hits = render(endpoint, [target], 0, sensor)
        np.testing.assert_allclose(hits.points_m, [sensor + [1. - RADIUS_M, 0., 0.]])

        original = generate(SEED, 0)
        for before, after in zip(original, beside_route(original)):
            self.assertTrue(after.isValid())
            self.assertTrue((after.centers_m[:, Y] + after.half_m[Y] < 0).all())
            np.testing.assert_allclose(np.diff(before.centers_m[:, Y]), np.diff(after.centers_m[:, X]))
