"""Faults of the eighth run on the robot (2026-12-30, 04:41). See recordings/README.md."""
import json
import math
import time
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.mover import ArmMover
from jetauto_panel.arm.profile import profile
from jetauto_panel.drive import approach as ap
from jetauto_panel.drive.spot_driver import UpTo
from jetauto_panel.grip.container import Rim
from jetauto_panel.grip.plan import GripPlan, fits_here, place_to_stand, plan_put_into, plan_release
from jetauto_panel.navigation import into_closest as ic
from jetauto_panel.navigation.annotations import CONTAINER as BOX, Marker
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


class TouchesTheBox(unittest.TestCase):
    """In the simulation it stood 1 mm in a box, and every way was blocked, also back: the arm stayed above it and the tidying ended."""
    CORNER = np.array([(ap.FOOTPRINT['front'] - 0.01, y) for y in np.linspace(0.05, 0.15, 8)])

    def test_gets_away(self):
        self.assertGreater(ap.clearance(self.CORNER, (-1.0, 0.0))[0], 0.5)

    def test_but_not_into_it_or_along_it(self):
        for way in ((1.0, 0.0), (0.0, 1.0), (0.0, -1.0)):
            self.assertLess(ap.clearance(self.CORNER, way)[0], 0.01)

    def test_nor_into_something_behind(self):
        behind = np.array([(-ap.FOOTPRINT['back'] - 0.05, 0.0)])
        self.assertLess(ap.clearance(np.vstack([self.CORNER, behind]), (-1.0, 0.0))[0], 0.06)


class LettingGo(unittest.TestCase):
    """16 of 16 were put in, but in 1.4 s the arm went down by 3 cm, and up again, and let go above the rim all the same. The plan was made after
    the robot had arrived, 1.4 s. rims.json: what was held and the rim, four of them as they were measured."""
    CORRECTION = 14.6, 8.4, 6.0
    MOVES = ArmMover.FREE, ArmMover.PERIOD

    def setUp(self):
        rows = json.loads((Path(__file__).resolve().parent.parent / 'data/eighth_run/rims.json').read_text())
        self.all = [(GripPlan({'width': r['width'], 'length': r['length']}, top=tuple(r['top']), target=tuple(r['target']), tilt=r['tilt'],
                              path=[None, np.array(r['path'])]), Rim(**r['rim'])) for r in rows]

    def ready(self, held, rim):
        """(distance from which it is put in, servos with the arm raised, plan made on the way there)"""
        distance, raised = place_to_stand(held, rim, np.array([500.0, 600, 120, 250, 500]), self.CORRECTION)
        now = np.array(raised.path[0])
        return distance, now, plan_put_into(held, rim.ahead(distance), now, self.CORRECTION)

    def seconds(self, *way):
        return profile(way, *self.MOVES)[-1].t

    def test_quick_and_not_from_higher_than_before(self):
        for held, rim in self.all:
            distance, now, ahead = self.ready(held, rim)
            for beside in (-6.0, 8.0):                          # it does not stop exactly there
                there = rim.ahead(distance + beside).moved(math.radians(beside / 6))
                plan = plan_release(held, there, now, self.CORRECTION, ahead, *self.MOVES)
                self.assertEqual(plan.problem, '')
                self.assertTrue(plan.at_once)
                self.assertLess(self.seconds(now, *plan.way, plan.path[1]) + self.seconds(plan.path[1], plan.path[0]), 1.7)          # 2.6 - 3.1
                self.assertLess(plan.target[2] - geo.FLOOR_Z, 296)                                      # the highest of the 16
                self.assertGreater(plan.inwards, 30)

    def test_the_plan_made_on_the_way_is_used(self):
        for held, rim in self.all:
            distance, now, ahead = self.ready(held, rim)
            self.assertIsNotNone(fits_here(ahead, rim.ahead(distance + 5), now, self.CORRECTION, *self.MOVES))

    def test_but_not_where_it_would_touch(self):
        for held, rim in self.all:
            distance, now, ahead = self.ready(held, rim)
            there = rim.ahead(distance)
            higher = replace(there, height=there.height + 60, line=tuple((x, y, h + 60) for x, y, h in there.line))
            for other in (rim.ahead(distance + 80), higher):
                self.assertIsNone(fits_here(ahead, other, now, self.CORRECTION, *self.MOVES))

    def test_into_a_low_one_it_falls_15_cm_at_most(self):
        for held, rim in self.all:
            low = replace(rim, height=120.0, highest=120.0, inside=5.0, line=tuple((x, y, 120.0) for x, y, h in rim.line))
            plan = self.ready(held, low)[2]
            self.assertEqual(plan.problem, '')
            self.assertLess(plan.target[2] - geo.FLOOR_Z, 150)


class WhatComesNext(unittest.TestCase):
    """The robot stood 1 s after each grip and 0.7 s after each object it had put in, to find out where to go."""

    def setUp(self):
        self.calls = []

        def calculate(function, *args):
            self.calls.append(args)
            time.sleep(0.05)
            return function(*args)
        self.ahead = ic.Ahead(calculate)
        self.box = Marker(1, BOX, 1.0, 0.0, height=0.2)
        self.where = lambda start, box: (box.x, start)

    def test_is_used_if_nothing_has_moved(self):
        self.ahead.begin(lambda: self.ahead.get(self.where, (0.0, 0.0, 0.1), self.box))
        self.assertEqual(self.ahead.get(self.where, (0.005, -0.004, 0.11), replace(self.box, x=1.01)), (1.0, (0.0, 0.0, 0.1)))         # waits for it
        self.assertEqual(len(self.calls), 1)

    def test_is_calculated_again_if_something_has(self):
        self.ahead.begin(lambda: self.ahead.get(self.where, (0.0, 0.0, 0.1), self.box))
        self.assertEqual(self.ahead.get(self.where, (0.0, 0.0, 0.1), replace(self.box, x=1.05))[0], 1.05)
        self.assertEqual(self.ahead.get(self.where, (0.05, 0.0, 0.1), self.box)[1][0], 0.05)
        self.ahead.FRESH = 0.0
        self.ahead.get(self.where, (0.0, 0.0, 0.1), self.box)
        self.assertEqual(len(self.calls), 4)

    def test_a_failure_does_not_matter(self):
        failed = []
        self.ahead.begin(lambda: 1 / 0, failed.append)
        self.assertEqual(self.ahead.get(self.where, (0.0, 0.0, 0.1), self.box)[0], 1.0)
        self.assertEqual(len(failed), 1)


class WallOfABox(unittest.TestCase):
    """The lidar has to see the front of a box, else it is not put in without an image."""
    RIM = Rim(240.0, 242.0, (420.0, 10.0), 0.1, 250.0, 0.0, ends=(150.0, 150.0))

    def wall(self, behind, n=20):
        return np.array([self.RIM.place(behind, left) for left in np.linspace(-140, 140, n)])

    def test_there(self):
        self.assertAlmostEqual(self.RIM.wall_at(self.wall(18.0), 60.0), 18.0, places=3)

    def test_not_there(self):
        for points in (np.zeros((0, 2)), self.wall(200.0), self.wall(5.0, 5), self.wall(5.0) + [[60.0 * (i % 2) - 30.0, 0.0] for i in range(20)]):
            self.assertIsNone(self.RIM.wall_at(points, 60.0))


if __name__ == '__main__':
    unittest.main()
