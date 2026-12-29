"""What went wrong in the fifth run on the robot, 2026-12-29 (feature_definitions/put_into_closest.md): outlines, places and sizes are
those of the recording. Nothing real is moved."""
import json
import math
import os
import tempfile
import threading
import types
import unittest
from unittest import mock

import numpy as np

from helpers import FakeArm, FakeJoints, IMAGING, fast_clock, grip_at
from jetauto_panel.arm import geometry as geo
from jetauto_panel.drive.spot_driver import ToPlace
from jetauto_panel.grip import grip_widget as gw
from jetauto_panel.grip.drive_closer import DriveCloser
from jetauto_panel.grip.plan import LEVEL, fingers_apart, is_level, plan_grip
from jetauto_panel.navigation import into_closest as ic
from jetauto_panel.navigation.annotations import CONTAINER, OBJECT, Marker
from jetauto_panel.tracking import object_tracker as ot

# The mark of the high box at 254, 264 and 354 s: one corner is missing. And as it was seen from 363 s on
CORNER_MISSING = [[0.891, -0.693], [0.895, -0.682], [0.891, -0.674], [0.883, -0.654], [0.826, -0.644], [0.513, -0.69], [0.447, -0.731],
                  [0.367, -0.786], [0.363, -0.8], [0.365, -0.813], [0.407, -0.875], [0.445, -0.929], [0.518, -1.003], [0.531, -1.005],
                  [0.869, -0.752], [0.876, -0.738], [0.882, -0.723]]
COMPLETE = [[0.511, -1.02], [0.929, -0.717], [0.77, -0.497], [0.352, -0.8]]
LIGHTER = 12, 24                     # mm high, wide
CORRECTION = 14.6, 8.4, 6.0

setUpModule, tearDownModule = fast_clock()


class Box(unittest.TestCase):
    """Taken for a round container, it was approached over a corner, where nothing can be put in (263 and 363 s)."""

    @staticmethod
    def container(outline):
        x, y = np.mean(outline, axis=0)
        return Marker(4, CONTAINER, float(x), float(y), outline=[list(map(float, p)) for p in outline], height=0.23)

    def test_a_box_without_one_corner_is_a_box(self):
        self.assertTrue(ic.is_box(self.container(CORNER_MISSING)))
        self.assertTrue(ic.is_box(self.container(COMPLETE)))

    def test_round_ones_are_not(self):
        angles = np.linspace(0, math.tau, 40, endpoint=False)
        for wide in (1.0, 0.8):
            for turned in np.radians(range(0, 90, 15)):
                a = np.c_[0.15 * np.cos(angles), 0.15 * wide * np.sin(angles)]
                c, s = math.cos(turned), math.sin(turned)
                self.assertFalse(ic.is_box(self.container(a @ np.array([[c, s], [-s, c]]) + (1.0, 0.0))), (wide, turned))


class Flat(unittest.TestCase):
    """The lighter was missed at 302, 321 and 484 s: the gripper was tilted, one fingertip 9 - 11 mm higher than the other."""

    def test_level_only_near_the_robot(self):
        for closing in (0, 45, 90, 135):
            near = plan_grip(grip_at(187, 10, *LIGHTER, closing), IMAGING, CORRECTION)
            self.assertEqual(near.problem, '')
            self.assertLessEqual(fingers_apart(near), LEVEL, closing)
        far = plan_grip(grip_at(225, 10, *LIGHTER, 0), IMAGING, CORRECTION)
        self.assertFalse(is_level(far))
        self.assertTrue(is_level(plan_grip(grip_at(225, 10, 50, 24, 0), IMAGING, CORRECTION)))           # high enough for a tilted gripper

    def closer(self, at, drives):
        """The things lie at `at` (mm, base_link). drives: how far the robot really gets each time, as a share of the wanted way."""
        self.at, self.ways = np.array(at, float), []
        follower = types.SimpleNamespace(pose=ot.OdomPose(0.0, 0.0, 0.0), K=np.eye(3))

        def straight(way, cancelled, say):
            really = 1000 * way * drives[len(self.ways)]
            self.ways.append(way)
            self.at[0] -= really
            follower.pose = ot.OdomPose(follower.pose.x + really, 0.0, 0.0)
            return True, 'Arrived'
        plan = lambda: plan_grip(grip_at(*self.at, *LIGHTER, 0), IMAGING, CORRECTION)
        grip = types.SimpleNamespace(say=lambda text: None, arm_waits_near_imaging=lambda: True, plans=[plan()], select=types.SimpleNamespace(value=0),
                                     mover=types.SimpleNamespace(stop_event=threading.Event()))
        closer = DriveCloser(grip, types.SimpleNamespace(straight=straight), follower)
        closer.after_drive = lambda ok, reason: None

        def find():
            grip.plans = [plan()]
        grip.find_grips = find
        return closer, grip

    def test_drives_nearer_until_the_gripper_is_level(self):
        with mock.patch('jetauto_panel.grip.drive_closer.object_at', lambda *a: 0):
            closer, grip = self.closer((212, 10), (1.0,))
            self.assertTrue(closer.wanted(grip.plans[0]))
            self.assertTrue(is_level(closer(grip.plans[0])))
            self.assertEqual(len(self.ways), 1)
            closer, grip = self.closer((212, 10), (0.1, 1.0))                               # comes to a stop too early
            self.assertTrue(is_level(closer(grip.plans[0])))
            self.assertEqual(len(self.ways), 2)
            closer, grip = self.closer((212, 10), (0.0, 0.0, 0.0))                          # does not move at all: grips as well as it can
            self.assertEqual(closer(grip.plans[0]).problem, '')
            self.assertEqual(len(self.ways), 2)


    def test_it_does_not_drive_back_from_there(self):
        """Being nearer counted as 4 cm beside the best place: it drove back, and looked again (found in the simulation)."""
        closer, grip = self.closer((183, 10), ())
        self.assertFalse(closer.wanted(grip.plans[0]))
        self.assertTrue(closer.wanted(plan_grip(grip_at(172, -25, 50, 24, 90), IMAGING, CORRECTION)))        # something high

    def test_something_long_does_not_touch_the_robot(self):
        def mouse(turned):
            c, s = math.cos(turned), math.sin(turned)
            corners = np.array([[-51, -26], [51, -26], [51, 26], [-51, 26]]) / 1000 @ np.array([[c, s], [-s, c]])
            return Marker(26, OBJECT, 1.0, 0.0, outline=(corners + (1.0, 0.0)).tolist(), height=0.03)
        for turned in np.radians(range(0, 180, 15)):
            near = ic.nearer(mouse(turned), math.pi)
            front = ic.GRIPS_AT - near - max(1.0 - x for x, _ in mouse(turned).outline)
            self.assertGreater(front, ic.FRONT + 0.004)
        self.assertEqual(ic.nearer(mouse(math.pi / 2), math.pi), ic.NEARER)                  # lies crosswise
        self.assertLess(ic.nearer(mouse(0.0), math.pi), 0.01)
        self.assertEqual(ic.nearer(Marker(1, OBJECT, 1.0, 0.0, height=0.05), math.pi), 0.0)


class NeverEnding(unittest.TestCase):
    def test_a_drive_ends_even_if_the_place_wavers(self):
        """Each correction by the camera starts the time without progress anew."""
        drive = ToPlace((0.4, 0.0, 0.0), np.zeros((0, 2)), 0.02, None, None)
        far, now = np.array([[3.0, 3.0]]), 0.0
        while now < 60.0:
            command = drive.step(now, 0.05, (0.0, 0.0, 0.0), far, 0.0, (0.02 * (int(now) % 2), 0.0))      # and it does not move
            if command.done:
                break
            now += 0.05
        self.assertTrue(command.done and not command.ok)
        self.assertAlmostEqual(now, 14.0, delta=0.2)


class Floor(FakeArm):
    """Servos 2 and 3 give way when the fingertips press on it."""
    def __init__(self, floor, **kwargs):
        super().__init__(**kwargs)
        self.floor, self.lowest = floor, math.inf

    def send_servos(self, duration, targets):
        super().send_servos(duration, targets)
        q = [self.pos[i] for i in range(1, 6)]
        height = geo.tip_position(q, geo.pulse_to_opening(self.pos[10]))[2]
        self.lowest = min(self.lowest, height)
        if any(i == 2 for i, _ in dict(targets).items()) and height < self.floor:
            self.pos[2] += 1.6 * (self.floor - height)
            self.pos[3] -= 1.5 * (self.floor - height)


class Feeling(unittest.TestCase):
    def grip(self, floor, height=LIGHTER[0]):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        config = os.path.join(folder.name, 'config.json')
        with open(config, 'w') as f:
            json.dump({'imaging_pose': IMAGING, 'correction_mm': [0, 0, 6]}, f)
        arm = Floor(geo.FLOOR_Z + floor, object_width=LIGHTER[1])
        w = gw.GripWidget(arm, FakeJoints(), config)
        w.image_pulses = np.array(IMAGING, float)
        w.plans = [w.plan(grip_at(187, 10, height, LIGHTER[1]))]
        w.select.options, w.select.value = {'1': 0}, 0
        closed_at, close = [], w.mover.close_gripper

        def closing(*args, **kwargs):
            closed_at.append(geo.tip_position(w.mover.arm, LIGHTER[1])[2] - geo.FLOOR_Z)
            return close(*args, **kwargs)
        w.mover.close_gripper = closing
        w.run('grip', w.grip)
        self.assertTrue(w.busy.acquire(timeout=60))
        w.busy.release()
        self.assertIsNotNone(w.held, w.status.object)
        planned = geo.tip_position(w.plans[0].path[1], LIGHTER[1])[2] - geo.FLOOR_Z
        return closed_at[0], planned, arm

    def test_closes_on_the_floor_wherever_it_is(self):
        heights = []
        for floor in (3.0, 6.0, 8.0):
            at, _, arm = self.grip(floor)
            heights.append(at)
            self.assertAlmostEqual(at, floor, delta=3.0)
            self.assertGreater(arm.lowest, arm.floor - 6)                                  # presses only lightly
        self.assertGreater(heights[2] - heights[0], 3.0)

    def test_as_planned_without_a_floor(self):
        at, planned, _ = self.grip(-40.0)
        self.assertAlmostEqual(at, planned, delta=0.5)

    def test_not_for_something_high(self):
        at, planned, _ = self.grip(-40.0, height=50)
        self.assertAlmostEqual(at, planned, delta=0.5)


class Quicker(unittest.TestCase):
    def test_plans_only_for_what_lies_near(self):
        planned = []
        w = types.SimpleNamespace(mover=types.SimpleNamespace(check_stop=lambda: None), image_pulses=np.array(IMAGING, float), highest_z=None,
                                  matters=lambda top: math.dist(top[:2], (190, 0)) < ic.MATTERS, allowed=lambda plan: True)

        class Enough(Exception):
            pass

        def plan(grip):
            planned.append(grip['object_index'])
            return plan_grip(grip, w.image_pulses)
        w.plan = plan
        near, far = grip_at(190, 0, 50, 25), {**grip_at(190, 230, 50, 25), 'object_index': 1}
        try:
            gw.GripWidget.plan_all(w, {'grips': [far, near, near]})
        except AttributeError:
            pass                                                 # what it shows after planning is not there
        self.assertEqual(planned, [0])

    def drive(self, moves):
        """The own driver finds no way until it has got away from the things beside it. Returns what was tried."""
        tried = []

        class Nav2(Exception):
            pass

        def drive_short(*args):
            tried.append('own')
            return tried[-2:] == ['away', 'own'] and moves

        def get_away(*args):
            tried.append('away')
            return moves

        def avoid(outlines):
            tried.append('nav2')
            raise Nav2
        chain = types.SimpleNamespace(steps=4, start_pose=lambda: (0.0, 0.0, 0.0), robot=lambda: (0.0, 0.0, 0.0), drive_short=drive_short,
                                      get_away=get_away, check=lambda: None, wait_for_the_arm=lambda: None, back_off=lambda goes_on: None,
                                      nav=types.SimpleNamespace(avoid=avoid))
        try:
            self.assertTrue(ic.IntoClosest.drive(chain, 'the object', (0.4, 0.0, 0.0), None, []))
        except Nav2:
            pass
        return tried

    def test_own_driver_again_after_getting_away(self):
        """Nav2 took over 5 times and needed 40 s altogether."""
        self.assertEqual(self.drive(moves=True), ['own', 'away', 'own'])
        self.assertEqual(self.drive(moves=False), ['own', 'away', 'nav2'])


if __name__ == '__main__':
    unittest.main()
