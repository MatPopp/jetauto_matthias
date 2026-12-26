"""What driving closer to an object needs from the drivers: the object is no obstacle, and backing off."""
import math
import time
import types
import unittest

import numpy as np

from jetauto_panel.drive import navigate

from helpers import FakeDriveNode, FakeDriveWidget

try:
    from jetauto_panel.drive.spot_driver import SpotDriver
except ImportError:  # ROS 2 not sourced
    SpotDriver = None


class Obstacles(unittest.TestCase):
    def test_the_object_itself_is_no_obstacle(self):
        seen_at_spot, elsewhere = (0.6, 0.0), (0.6, 0.4)
        points = [seen_at_spot, elsewhere]
        normal = navigate.Navigator().step(0.05, (0, 0, 0), seen_at_spot, points, 0.0, 0.0)
        self.assertIn('something stands at the spot', normal.text)
        to_object = navigate.Navigator(object_at=seen_at_spot)
        command = to_object.step(0.05, (0, 0, 0), seen_at_spot, points, 0.0, 0.0)
        self.assertFalse(command.done, command.text)
        np.testing.assert_allclose(to_object.obstacles((0, 0, 0), points, 0.0), [elsewhere], atol=0.05)


@unittest.skipIf(SpotDriver is None, 'ROS 2 is not sourced')
class AngledStart(unittest.TestCase):
    """Driving up to a container from 19 degrees off, as recorded on the robot (navigate.py with `face`)."""

    def test_drives_and_turns_at_once(self):
        rim = [(0.65, y) for y in np.linspace(-0.15, 0.15, 7)]             # the front of the container, facing x
        navigator = navigate.Navigator(face=0.0, via=(0.25, 0.0), known=rim)
        x, y, yaw, dt = 0.0, 0.0, math.radians(-19), 0.05
        track = []
        for i in range(200):
            goal = (0.25, 0.0) if navigator.via is not None else (0.45, 0.0)
            command = navigator.step(dt, (x, y, yaw), goal, np.array([(-2.0, 0.0)]), 0.0, i * dt)
            if command.done:
                break
            c, s = math.cos(yaw), math.sin(yaw)
            x, y = x + dt * (c * command.vx - s * command.vy), y + dt * (s * command.vx + c * command.vy)
            yaw += dt * command.wz
            track.append((math.hypot(command.vx, command.vy), command.wz, yaw))
        self.assertTrue(command.ok, command.text)
        self.assertGreater(track[5][0], 0.02)                              # no turning on the spot first
        self.assertGreater(track[5][1], 0.05)
        self.assertGreaterEqual(min(t[2] for t in track), math.radians(-20))
        self.assertLess(abs(yaw), 0.1)
        self.assertLess(math.dist((x, y), (0.45, 0.0)), 0.04)


class Back(unittest.TestCase):
    def test_refuses_if_something_is_behind(self):
        node = FakeDriveNode()
        odometry = types.SimpleNamespace(pose=types.SimpleNamespace(x=0.0, y=0.0), pose_time=time.monotonic())
        lidar = types.SimpleNamespace(points=[(-0.17, 0.0)], scan_time=time.monotonic())
        ok, reason = SpotDriver(node, FakeDriveWidget(), odometry, lidar).straight(-0.05)
        self.assertFalse(ok)
        self.assertIn('behind', reason)
        self.assertTrue(all(speeds == (0.0, 0.0, 0.0) for _, *v in node.sent for speeds in [tuple(v)]))

    def test_straight_ahead_and_back_the_wanted_distance(self):
        for distance, quick in ((0.05, False), (-0.05, False), (-0.1, True)):
            node, lidar = FakeDriveNode(), types.SimpleNamespace(points=[(0.0, 1.0)], scan_time=time.monotonic() + 60)
            pose = types.SimpleNamespace(x=0.0, y=0.0)

            class Odometry:                                  # perfect: moves as commanded
                @property
                def pose(self):
                    pose.x = 1000 * sum(0.05 * speeds[1] for speeds in node.sent)
                    return types.SimpleNamespace(x=pose.x, y=0.0)
                pose_time = property(lambda self: time.monotonic())
            self.assertEqual(SpotDriver(node, FakeDriveWidget(), Odometry(), lidar).straight(distance, quick=quick), (True, 'Arrived'))
            self.assertAlmostEqual(pose.x / 1000, distance, delta=0.006)
            self.assertEqual(node.sent[-1][1:], (0.0, 0.0, 0.0))


if __name__ == '__main__':
    unittest.main()
