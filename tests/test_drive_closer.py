"""What driving closer to an object needs from the drivers: the object is no obstacle, and backing off."""
import unittest

import numpy as np

from jetauto_panel.drive import navigate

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
        sent = []

        class Node:
            def publish_velocity(self, *v):
                sent.append(v)

        class Widget:
            interrupt = None

            def pause(self):
                pass

            def resume(self):
                pass

        import time
        import types
        odometry = types.SimpleNamespace(pose=types.SimpleNamespace(x=0.0, y=0.0), pose_time=time.monotonic())
        lidar = types.SimpleNamespace(points=[(-0.17, 0.0)], scan_time=time.monotonic())
        ok, reason = SpotDriver(Node(), Widget(), odometry, lidar).back(0.05)
        self.assertFalse(ok)
        self.assertIn('behind', reason)
        self.assertTrue(all(v == (0.0, 0.0, 0.0) for v in sent))


if __name__ == '__main__':
    unittest.main()
