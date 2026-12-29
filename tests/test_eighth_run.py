"""Faults of the eighth run on the robot (2026-12-30, 04:41). See recordings/README.md."""
import math
import unittest

import numpy as np

from jetauto_panel.drive.spot_driver import UpTo
from jetauto_panel.search.finder import CONTAINER
from jetauto_panel.search.memory import Entry, Memory, Sighting, overlap
from test_seventh_run import DT, NOTHING, outline


def corners(x, y, long, wide, turned):
    c, s = math.cos(turned), math.sin(turned)
    return np.array([(-.5, -.5), (.5, -.5), (.5, .5), (-.5, .5)]) * (long, wide) @ np.array([[c, s], [-s, c]]) + (x, y)


def seen(x, y, long, wide, turned=0.2, cut=(), distance=0.7):
    return Sighting(CONTAINER, np.array([x, y], float), corners(x, y, long, wide, turned), (long, wide), 0.2, distance, -2.0,
                    not cut, tuple(cut), to_edge=distance - 0.2)


class TwoBoxesInOneOutline(unittest.TestCase):
    """102.7 s: over the edge of the cardboard box the camera saw the grey one, both in one outline, for as long as the robot put something
    in. The mark of the grey box moved 28 cm, onto the cardboard box, and for the rest of the run it was not used."""

    def setUp(self):
        self.memory = Memory()
        for i, views in enumerate(([seen(1.11, -0.20, 0.49, 0.31)] * 4, [seen(0.88, -0.79, 0.33, 0.26)] * 4)):
            entry = Entry(i, CONTAINER, views[0].center, views[0].outline, views[0].size, 0.2)
            for view in views:
                entry.add(view)
            self.memory.entries.append(entry)
        self.grey, self.cardboard = self.memory.entries

    def check(self):
        self.assertLess(math.dist(self.grey.center, (1.11, -0.20)), 0.02)
        np.testing.assert_allclose(self.grey.size, (0.49, 0.31), atol=0.02)

    def test_both_in_one_outline(self):
        for _ in range(12):
            self.memory._add(self.grey, seen(1.05, -0.51, 0.56, 0.43, cut=('right', 'near')))
        self.check()

    def test_not_onto_another_one(self):
        for _ in range(12):
            self.memory._add(self.grey, seen(0.95, -0.62, 0.45, 0.30))
        self.assertLess(overlap(self.grey.outline, self.cardboard.outline), 0.1)

    def test_a_corner_at_a_slant(self):
        """773 s: it was no rectangle any more, and the mark grew to 57 x 56 cm."""
        view = seen(1.20, -0.06, 0.53, 0.26, cut=('right', 'far'))
        view.outline = np.array([(1.0, -0.2), (1.3, -0.3), (1.45, 0.05), (1.1, 0.1), (0.95, 0.0)])
        view.__post_init__()
        self.assertFalse(view.box)
        for _ in range(12):
            self.memory._add(self.grey, view)
        self.check()

    def test_really_moved(self):
        for _ in range(12):
            self.memory._add(self.grey, seen(1.30, 0.05, 0.49, 0.31))
        self.assertLess(math.dist(self.grey.center, (1.30, 0.05)), 0.02)


class NoRoomToTurn(unittest.TestCase):
    """434 s: at the place before the box, but two small things lay where it had to turn. It stood there for two minutes, until STOP."""

    def drive(self, always, seconds=60.0, start=(0.332, -0.498, 0.99)):
        place = 0.332, -0.498, -0.61
        drives, pose, late = UpTo(place[:2], place[2], NOTHING, always, True), np.array(start), [np.zeros(3)] * 3
        for i in range(int(seconds / DT)):
            command = drives.step(i * DT, DT, tuple(pose), np.array([(-3.0, 0.0)]), 0.0, ((place[:2], place[2], None, True), tuple(pose)))
            if command.done or drives.passed:
                break
            late.append(np.array([command.vx, command.vy, command.wz]))
            vx, vy, wz = late.pop(0)
            c, s = math.cos(pose[2]), math.sin(pose[2])
            pose = pose + DT * np.array([c * vx - s * vy, s * vx + c * vy, wz])
        return command, drives, i * DT

    def test_ends(self):
        command, drives, seconds = self.drive(np.vstack([outline(0.452, -0.311, 0.034, 0.034), outline(0.396, -0.242, 0.058, 0.105)]))
        self.assertTrue(command.done)
        self.assertFalse(command.ok)
        self.assertLess(seconds, 10.0)

    def test_with_room(self):
        _, drives, seconds = self.drive(NOTHING)
        self.assertTrue(drives.passed)
        self.assertLess(seconds, 6.0)

    def test_never_forever(self):
        """Whatever it waits for."""
        drives = UpTo((0.0, 0.0), 0.0, NOTHING, NOTHING, True)
        for i in range(1000):
            command = drives.step(i * 0.1, 0.1, (0.0, 0.0, 0.0), np.array([(-3.0, 0.0)]), 0.0, (((0.0, 0.0), 0.0, None, True), (0.0, 0.0, 0.0)))
            if command.done:
                break
        self.assertTrue(command.done)
        self.assertLess(i * 0.1, 30.0)


if __name__ == '__main__':
    unittest.main()
