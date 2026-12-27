"""Finding the robot in a saved map (navigation/locate.py). No ROS."""
import math
import unittest

import numpy as np

from jetauto_panel.navigation.locate import locate

RES, ORIGIN = 0.05, (-1.0, -2.0)


def room(*boxes, size=(120, 90)):
    grid = np.zeros((size[1], size[0]), np.int8)
    grid[0, :] = grid[-1, :] = grid[:, 0] = grid[:, -1] = 100
    for x0, x1, y0, y1 in boxes:
        grid[int((y0 - ORIGIN[1]) / RES):int((y1 - ORIGIN[1]) / RES), int((x0 - ORIGIN[0]) / RES):int((x1 - ORIGIN[0]) / RES)] = 100
    return grid


def scan(grid, x, y, yaw):
    """What the robot's lidar (216 degrees, ahead) sees from there, in base_link."""
    angles = np.radians(np.arange(-108.0, 109.0, 0.9))
    steps = np.arange(0.05, 8.0, 0.01)
    world = angles + yaw
    px, py = x + np.outer(np.cos(world), steps), y + np.outer(np.sin(world), steps)
    i = np.clip(((px - ORIGIN[0]) / RES).astype(int), 0, grid.shape[1] - 1)
    j = np.clip(((py - ORIGIN[1]) / RES).astype(int), 0, grid.shape[0] - 1)
    hit = grid[j, i] == 100
    ranges = steps[np.argmax(hit, 1)]
    return np.stack([ranges * np.cos(angles), ranges * np.sin(angles)], 1)[hit.any(1)]


class Locating(unittest.TestCase):
    ROOM = room((1.6, 2.0, -0.4, 0.4), (-1.0, 0.0, 1.2, 1.6), (3.0, 3.2, -2.0, -0.8))

    def test_finds_itself(self):
        for x, y, yaw in ((0.3, 0.2, 0.4), (3.6, 1.0, -2.5), (0.0, -1.2, 1.7)):
            found = locate(self.ROOM, RES, ORIGIN, scan(self.ROOM, x, y, yaw))
            self.assertTrue(found.sure, found)
            self.assertLess(math.hypot(found.pose[0] - x, found.pose[1] - y), 0.1, found)
            self.assertLess(abs(math.remainder(found.pose[2] - yaw, math.tau)), math.radians(4), found)

    def test_not_sure_where_places_look_alike(self):
        empty = room()                        # a bare rectangle looks the same turned around
        found = locate(empty, RES, ORIGIN, scan(empty, 0.5, -0.5, 0.0))
        self.assertFalse(found.sure, found)

    def test_not_sure_in_a_strange_room(self):
        elsewhere = room((0.5, 1.0, 0.3, 1.5), (2.5, 4.0, -0.2, 0.0), (1.0, 1.2, -2.0, -0.9))
        found = locate(self.ROOM, RES, ORIGIN, scan(elsewhere, 0.0, -0.5, 0.3))
        self.assertFalse(found.sure, found)

    def test_thorough(self):
        found = locate(self.ROOM, RES, ORIGIN, scan(self.ROOM, 0.3, -0.2, 1.0), thorough=True)
        self.assertTrue(found.sure)
        self.assertLess(math.hypot(found.pose[0] - 0.3, found.pose[1] + 0.2), 0.08)
        self.assertEqual((found.sure_score, found.sure_lead), (0.6, 0.07))

    def test_too_little_to_see(self):
        self.assertIsNone(locate(self.ROOM, RES, ORIGIN, np.zeros((10, 2))))


if __name__ == '__main__':
    unittest.main()
