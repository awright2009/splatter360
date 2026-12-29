"""Run with python tests/test_georeference.py using a local NumPy installation."""
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import georeference as geo


class Georeference(unittest.TestCase):
    def test_synthetic_flight(self):
        t = np.arange(101) / 10
        x = np.column_stack((t, np.sin(t), np.zeros_like(t)))
        r = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        east, north, up = (x @ r.T * 4).T
        m = geo.factors(32.)
        gps = np.column_stack((t, 32 + north/m[1], 179.99999 + east/m[0],
                               up+120, np.ones_like(t), t + 86399))
        gps[:, 2] = (gps[:, 2]+180) % 360 - 180
        poses = np.column_stack((t, x))
        a = geo.align(poses, gps, "MSLV")
        self.assertAlmostEqual(a["meters_per_unit"], 4.)
        np.testing.assert_allclose(a["rotation_to_east_north_up"], r, atol=1e-7)
        self.assertEqual(a["capture_utc"][-1], "2000-01-02T00:00:09.000Z")
        with self.assertRaises(ValueError):
            geo.align(poses, gps[[0, -1]], "MSLV")
        poses[:, 1:] = 0
        with self.assertRaises(ValueError):
            geo.align(poses, gps, "MSLV")


if __name__ == "__main__":
    unittest.main()
