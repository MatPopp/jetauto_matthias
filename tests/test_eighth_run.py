"""Faults of the eighth run on the robot (2026-12-30, 04:41). See recordings/README.md."""
import math
import unittest

import numpy as np

from jetauto_panel.drive.spot_driver import UpTo
from test_seventh_run import DT, NOTHING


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
