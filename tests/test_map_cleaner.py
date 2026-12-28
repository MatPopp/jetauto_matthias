"""What the lidar looks through leaves the map (navigation/map_cleaner.py). No ROS."""
import math
import unittest
from collections import deque

import numpy as np

from jetauto_panel.navigation.map_cleaner import NEEDED, MapCleaner, newest_placed, paint

RES = 0.05
ORIGIN = (-1.0, -2.0)


def grid(*points):
    g = np.zeros((80, 80), np.int8)
    for x, y in points:
        g[int((y - ORIGIN[1]) / RES), int((x - ORIGIN[0]) / RES)] = 100
    return g


def look(cleaner, distance, times=NEEDED, angle=0.0):
    """From (0, 0): beams around `angle` that see something `distance` away."""
    angles = angle + np.radians(np.arange(-20, 20.1, 0.9))
    for _ in range(times):
        cleaner.scan(np.zeros(2), angles, np.full(len(angles), distance))


class Cleaning(unittest.TestCase):
    def test_looked_through_is_free(self):
        cleaner, ghost = MapCleaner(RES), grid((1.02, 0.02))
        look(cleaner, 2.0, NEEDED - 1)
        self.assertEqual(cleaner.clean(ghost, ORIGIN).max(), 100)
        look(cleaner, 2.0, 1)
        self.assertEqual(cleaner.clean(ghost, ORIGIN).max(), 0)

    def test_seen_again_is_back_at_once(self):
        cleaner, thing = MapCleaner(RES), grid((1.02, 0.02))
        look(cleaner, 2.0)
        look(cleaner, 1.02, 1)
        self.assertEqual(cleaner.clean(thing, ORIGIN).max(), 100)

    def test_what_is_seen_stays(self):
        cleaner, wall = MapCleaner(RES), grid((2.02, 0.02))
        look(cleaner, 2.0, 10)
        self.assertEqual(cleaner.clean(wall, ORIGIN).max(), 100)

    def test_unseen_stays(self):
        cleaner = MapCleaner(RES)
        hidden = grid((1.52, 0.02), (-0.52, 0.02))          # behind what is seen, and behind the robot
        look(cleaner, 1.0, 10)
        np.testing.assert_array_equal(cleaner.clean(hidden, ORIGIN), hidden)

    def test_no_return_clears_nothing(self):
        cleaner, ghost = MapCleaner(RES), grid((1.02, 0.02))
        look(cleaner, math.inf, 10)
        self.assertEqual(cleaner.clean(ghost, ORIGIN).max(), 100)

    def test_under_the_robot(self):
        cleaner, ghost = MapCleaner(RES), grid((0.07, 0.07), (0.52, 0.02))
        cleaner.robot(0.0, 0.0, 0.3)
        self.assertEqual(cleaner.clean(ghost, ORIGIN).sum(), 100)


class Scans(unittest.TestCase):
    """The place of the very newest scan is mostly not known yet: it must not be thrown away with all of them."""

    def test_newest_of_which_the_place_is_known(self):
        scans = deque([1, 2, 3])
        self.assertEqual(newest_placed(scans, lambda scan: None if scan == 3 else 'here'), (2, 'here'))
        self.assertEqual(list(scans), [3])

    def test_none_is_known(self):
        scans = deque([1, 2])
        self.assertIsNone(newest_placed(scans, lambda scan: None))
        self.assertEqual(list(scans), [1, 2])



class Paint(unittest.TestCase):
    def test_low_things_for_nav2(self):
        grid = np.zeros((20, 30), np.int8)
        grid[3, 4] = -1
        painted = paint(grid, 0.05, (-0.5, -0.5), [[[0.01, 0.01], [0.11, 0.01], [0.11, 0.11], [0.01, 0.11]], [[0.52, 0.22]],
                                                   [[9.0, 9.0], [9.1, 9.0], [9.1, 9.1]]])
        self.assertEqual((painted == 100).sum(), 10)
        self.assertEqual((painted[11, 11], painted[14, 20], painted[3, 4]), (100, 100, -1))
        self.assertEqual((grid == 100).sum(), 0)


if __name__ == '__main__':
    unittest.main()
