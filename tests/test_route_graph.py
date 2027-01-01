"""Synthetic regression checks for offline multi-block alignment."""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from loop_closure import optimize
from merge_graph import basis, rotate, transform_views, unit


class RouteGraph(unittest.TestCase):
    def setUp(self):
        self.owners = np.repeat(np.arange(3), 4)
        self.poses = np.zeros((12, 10))
        self.poses[:, 0] = np.arange(12)
        self.poses[:, 1] = np.arange(12) * 0.03
        self.poses[:, 3] = self.owners
        self.poses[:, 4] = self.poses[:, 9] = 1
        self.prior = np.tile(np.vstack((np.eye(3), np.zeros(3))), (3, 1, 1))
        self.prior[:, 3, 2] = np.arange(3)
        xyz = np.random.default_rng(41).normal(size=(400, 3))
        self.points = np.column_stack(
            (np.arange(400), xyz, np.ones(400), np.zeros(400), np.full(400, 8))
        )

    def solve(self):
        return optimize(self.poses, self.owners, self.prior, {(0, 2): self.points})[0]

    def test_closure_and_holdout(self):
        result = self.solve()
        self.points[::5, 1:4] += 5000
        np.testing.assert_allclose(result, self.solve())
        self.assertLess(np.linalg.norm(result[2, 3] - result[0, 3]), 0.1)
        blocks = np.array([[i, 4 * i, 4 * i + 3, 4] for i in range(3)])
        path, owners = transform_views(self.poses, blocks, self.prior, result)
        np.testing.assert_array_equal(owners, self.owners)
        np.testing.assert_allclose(path[:, 0], self.poses[:, 0])
        self.assertLess(np.abs(np.diff(path[:, 3])).max(), 0.05)
        with self.assertRaises(ValueError):
            transform_views(self.poses, blocks[:-1], self.prior, result)

    def test_insufficient_support(self):
        for pair, points in [((0, 1), self.points), ((0, 2), self.points[:30])]:
            with self.assertRaisesRegex(ValueError, "non-neighbor"):
                optimize(self.poses, self.owners, self.prior, {pair: points})

    def test_rotate_sh3(self):
        rotation = np.array([[0.0, -1, 0], [1, 0, 0], [0, 0, 1]])
        a = np.zeros((1, 62), np.float32)
        a[0, 3] = a[0, 58] = 1
        coeff = np.arange(15, dtype=float) / 15
        a[0, 9:24] = coeff
        rotate(a, rotation, 2)
        directions = unit(np.random.default_rng(37).normal(size=(20, 3)))
        np.testing.assert_allclose(
            basis(directions) @ a[0, 9:24],
            basis(directions @ rotation) @ coeff,
            atol=1e-6,
        )
        np.testing.assert_allclose(a[0, 3:6], [0, 1, 0])
        np.testing.assert_allclose(a[0, 55:58], np.log(2))
        np.testing.assert_allclose(a[0, 58:], np.array([1, 0, 0, 1]) / np.sqrt(2))


if __name__ == "__main__":
    unittest.main()
