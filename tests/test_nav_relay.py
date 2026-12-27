"""What Nav2's speeds may do to the wheels (navigation/nav_relay.py). No ROS and nothing moves."""
import math
import unittest

import numpy as np

from jetauto_panel.drive import approach as ap
from jetauto_panel.navigation import nav_relay
from jetauto_panel.navigation.nav_relay import Relay

ANGLES = np.radians(np.arange(72.0, 291.0, 0.9))        # what the robot's lidar covers; 180 deg = ahead


def relay(points=(), top=1.0, arm=(), now=0.0):
    """points: (x, y) in base_link in m that the lidar sees."""
    r = Relay()
    r.heartbeat([top, *np.ravel(arm)], now)
    ranges = np.full(len(ANGLES), np.inf)
    for x, y in points:
        dx, dy = x - ap.LIDAR_POSITION, y
        angle = math.atan2(-dy, -dx) % (2 * math.pi)
        ranges[np.argmin(np.abs(ANGLES - angle))] = math.hypot(dx, dy)
    r.scanned = r.scan(ranges, ANGLES[0], ANGLES[1] - ANGLES[0], 0.02, now)
    return r


class Heartbeat(unittest.TestCase):
    def test_nothing_without_it(self):
        self.assertIsNone(Relay().command(0.2, 0, 0, 0.0))
        self.assertIsNone(relay(top=0.0).command(0.2, 0, 0, 0.0))

    def test_lost_gives_one_zero(self):
        r = relay()
        self.assertEqual(r.command(0.2, 0, 0, 0.1), (0.2, 0.0, 0.0))
        self.assertIsNone(r.tick(0.2))
        r.command(0.2, 0, 0, 0.28)
        self.assertEqual(r.tick(0.35), (0, 0, 0))
        self.assertIsNone(r.tick(0.4))
        self.assertIsNone(r.command(0.2, 0, 0, 0.4))

    def test_no_more_commands_gives_a_zero(self):
        r = relay()
        r.command(0.2, 0, 0, 0.0)
        r.heartbeat([1.0], 0.4)
        r.scanned = r.scan([np.inf], 0, 0.1, 0.02, 0.4)
        self.assertEqual(r.tick(0.4), (0, 0, 0))

    def test_old_lidar_data(self):
        r = relay()
        r.heartbeat([1.0], 0.6)
        self.assertIsNone(r.command(0.2, 0, 0, 0.6))


class Speeds(unittest.TestCase):
    def test_fastest_speed_of_the_heartbeat(self):
        vx, vy, wz = relay(top=0.1).command(0.16, 0.12, 0.4, 0.0)
        np.testing.assert_allclose((vx, vy, wz), (0.08, 0.06, 0.2))

    def test_backwards_only_slowly(self):
        vx, vy, wz = relay().command(-0.16, 0.04, 0.0, 0.0)
        np.testing.assert_allclose((vx, vy), (-nav_relay.BACKWARDS, 0.02))

    def test_too_slow_for_the_chassis(self):
        self.assertAlmostEqual(relay().command(0.02, 0, 0, 0.0)[0], 0.05)
        self.assertAlmostEqual(relay().command(0, 0, -0.1, 0.0)[2], -0.28)
        self.assertEqual(relay().command(0.005, 0, 0.02, 0.0), (0.0, 0.0, 0.0))


class Lidar(unittest.TestCase):
    def test_slower_and_stop_before_an_obstacle(self):
        far = relay([(0.8, 0.0)]).command(0.25, 0, 0, 0.0)[0]
        near = relay([(0.24, 0.0)]).command(0.25, 0, 0, 0.0)[0]
        touching = relay([(0.175, 0.0)]).command(0.25, 0, 0, 0.0)[0]
        self.assertEqual(far, 0.25)
        self.assertTrue(0 < near < 0.15, near)
        self.assertEqual(touching, 0.0)

    def test_a_wall_beside_does_not_stop_it(self):
        self.assertEqual(relay([(0.1, 0.19)]).command(0.2, 0, 0, 0.0)[0], 0.2)

    def test_the_arm_is_removed(self):
        ahead = [(0.2, 0.0)]
        self.assertLess(relay(ahead).command(0.2, 0, 0, 0.0)[0], 0.1)
        r = relay(ahead, arm=[(200.0, 0.0, ap.LIDAR_HEIGHT)])
        self.assertEqual(r.command(0.2, 0, 0, 0.0)[0], 0.2)
        self.assertFalse(np.isfinite(r.scanned).any())


if __name__ == '__main__':
    unittest.main()
