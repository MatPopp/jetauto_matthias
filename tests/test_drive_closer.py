"""What driving closer to an object needs from the drivers: the object is no obstacle, and backing off."""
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
