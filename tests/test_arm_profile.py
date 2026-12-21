import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from arm_profile import Limits, deviation, duration, profile

A = np.array([521, 361, 310, 72, 515.])
B = np.array([522, 238, 302, 209, 520.])
C = B + [0, -5, 3, -10, 0]


class Profile(unittest.TestCase):
    def check(self, way, limits):
        points = profile(way, limits)
        v = np.array([p.v for p in points])
        a = np.diff(v) / 0.05
        return points, v, a

    def test_ends_at_the_target(self):
        points, v, _ = self.check([A, B, C], Limits())
        np.testing.assert_allclose(points[0].q, A)
        np.testing.assert_allclose(points[-1].q, C)
        self.assertEqual(v[-1], 0.0)

    def test_limits(self):
        lim = Limits(v_max=200, a_max=500, j_max=3000)
        _, v, a = self.check([A, B], lim)
        self.assertLessEqual(v.max(), lim.v_max + 1e-6)
        self.assertLessEqual(np.abs(a).max(), lim.a_max + 1e-6)
        self.assertLessEqual(np.abs(np.diff(a[:-1])).max() / 0.05, lim.j_max * 1.01)

    def test_soft_landing(self):
        _, v, _ = self.check([A, B, C], Limits())
        self.assertLess(v[-2], 40)          # the last command is slow
        self.assertLess(abs(v[-2] - v[-3]), 15)

    def test_no_stop_at_the_corner(self):
        points, v, _ = self.check([A, B, C], Limits())
        i = int(np.argmin([np.abs(p.q - B).max() for p in points]))
        self.assertGreater(v[i], 30)
        self.assertLessEqual(deviation(points, [A, B, C]), Limits().blend)

    def test_short_and_empty_moves(self):
        self.assertEqual(len(profile([A, A])), 1)
        points = profile([A, A + [0, 2, 0, 0, 0]])
        np.testing.assert_allclose(points[-1].q, A + [0, 2, 0, 0, 0])
        self.assertLess(duration(points), 1.0)

    def test_duration_reasonable(self):
        self.assertLess(duration(profile([A, B])), 1.6)
        self.assertGreater(duration(profile([A, B])), 0.6)


if __name__ == '__main__':
    unittest.main()
