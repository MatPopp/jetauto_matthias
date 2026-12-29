"""Planning and execution of grips with a simulated arm. Nothing real is moved.

The tests of the execution need a shell where ROS 2 is sourced, they are skipped otherwise.
"""
import json
import math
import os
import tempfile
import time
import unittest
from unittest import mock

import numpy as np

from helpers import FakeArm, FakeJoints, IMAGING, grip_at, fast_clock
from jetauto_panel.arm import geometry as geo
from jetauto_panel.grip.plan import plan_grip, safe_way
from jetauto_panel.grip.suggestion import load_scene

try:
    from jetauto_panel.grip import grip_widget as gw
except ImportError:
    gw = None

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')


setUpModule, tearDownModule = fast_clock()


class Geometry(unittest.TestCase):
    def test_same_as_tf_of_the_robot(self):
        # tf base_link -> gripper_link, read from the robot for these servo positions
        np.testing.assert_allclose(geo.gripper_pose((520, 364, 317, 68, 515))[:3, 3], (176, 12, 224), atol=1)

    def test_floor_in_the_example_image(self):
        _, depth, camera = load_scene(os.path.join(ROOT, 'data/example_scene'))
        for u, v in ((60, 350), (560, 350), (560, 300), (200, 330), (30, 300)):
            d = np.median(depth[v - 4:v + 5, u - 4:u + 5])
            z = geo.camera_to_base(geo.unproject(u, v, d, camera), IMAGING)[2]
            self.assertAlmostEqual(z, geo.FLOOR_Z, delta=3, msg=f'pixel {u}, {v}')

    def test_solve(self):
        for x, y, z, closing, tilt in ((190, 0, -20, 90, 0), (200, 40, 10, 20, 0), (240, -50, -15, 130, 20)):
            c = np.array([math.cos(math.radians(closing)), math.sin(math.radians(closing)), 0])
            q = geo.solve((x, y, z), c, tilt, 20, IMAGING)
            self.assertIsNotNone(q)
            np.testing.assert_allclose(geo.tip_position(q, 20), (x, y, z), atol=0.5)
            pose = geo.gripper_pose(q)
            self.assertAlmostEqual(math.degrees(math.acos(-pose[2, 0])), tilt, delta=0.5)
            if tilt == 0:
                self.assertGreater(abs(pose[:3, 1] @ c), 0.999)
        self.assertIsNone(geo.solve((300, 0, -20), (0, 1, 0), 0, 20, IMAGING))

    def test_opening(self):
        for mm in (5, 20, 40, 57):
            self.assertAlmostEqual(geo.pulse_to_opening(geo.opening_to_pulse(mm)), mm, delta=0.3)
        self.assertGreater(geo.opening_to_pulse(5), geo.opening_to_pulse(40))


class Planning(unittest.TestCase):
    def test_goes_straight_down_to_the_object(self):
        plan = plan_grip(grip_at(190, 10, 29, 29), IMAGING)
        self.assertEqual(plan.problem, '')
        self.assertEqual(plan.tilt, 0)
        tips = np.array([geo.tip_position(q, 29) for q in plan.path])
        np.testing.assert_allclose(tips[:, :2], np.tile((190, 10), (len(tips), 1)), atol=1)
        self.assertTrue((np.diff(tips[:, 2]) < 0).all())
        self.assertAlmostEqual(tips[0, 2] - plan.top[2], 30, delta=1)

    def test_never_into_the_floor(self):
        for height, width in ((6, 5), (12, 11), (12, 40), (30, 30), (60, 20)):
            plan = plan_grip(grip_at(195, -20, height, width), IMAGING)
            self.assertEqual(plan.problem, '', msg=f'{height} mm high')
            for q in np.linspace(*plan.path, 10):
                self.assertGreater(geo.tip_position(q, width)[2], geo.FLOOR_Z + 2)
                # Not even if there is nothing that stops the fingers
                self.assertGreater(geo.tip_position(q, geo.pulse_to_opening(plan.close_pulse))[2], geo.FLOOR_Z - 0.5)

    def test_every_grip_is_tried(self):
        for grip in (grip_at(190, 0, 30, 30, rating='not grippable'), grip_at(190, 0, 30, 70), grip_at(190, 0, 2, 20)):
            plan = plan_grip(grip, IMAGING)
            self.assertEqual(plan.problem, '')
            self.assertTrue(plan.path)
            self.assertGreaterEqual(plan.target[2], geo.FLOOR_Z + 2.9)

    def test_out_of_reach(self):
        far = plan_grip(grip_at(330, 0, 30, 30), IMAGING)
        self.assertEqual(far.problem, 'out of reach')
        self.assertFalse(far.path)

    def test_wrist_turns_the_short_way(self):
        # closing forward / back and 14 mm wide: a quarter turn from the imaging pose, either side of the middle
        c = np.array([math.cos(math.radians(176)), math.sin(math.radians(176)), 0])
        for start5 in (515, 128, 856, 300):
            start = np.array(IMAGING, float)
            start[4] = start5
            q = geo.solve((190, 10, 10), c, 0, 20, start)
            self.assertIsNotNone(q)
            self.assertLess(abs(q[4] - start5), 0.5 * 180 / geo.DEG_PER_PULSE + 1)
        # the same grip is reached the same way, whatever the wrist did before it
        plans = [plan_grip(grip_at(190, 10, 14, 14), np.array(IMAGING, float), (14, 6, 0)) for _ in range(2)]
        self.assertEqual(plans[0].path[0][4], plans[1].path[0][4])

    def test_tall_neighbor(self):
        plan = plan_grip(grip_at(190, 10, 12, 12), IMAGING, highest_z=geo.FLOOR_Z + 50)
        self.assertEqual(plan.problem, '')
        self.assertGreater(geo.tip_position(plan.path[0], 12)[2], geo.FLOOR_Z + 58)

    def test_correction_moves_the_gripper(self):
        a = plan_grip(grip_at(190, 10, 29, 29), IMAGING)
        b = plan_grip(grip_at(190, 10, 29, 29), IMAGING, correction=(-8, 4, 6))
        opening = 29
        np.testing.assert_allclose(geo.tip_position(b.path[-1], opening) - geo.tip_position(a.path[-1], opening),
                                   (-8, 4, 6), atol=0.7)

    def test_way_back_lifts_first(self):
        plan = plan_grip(grip_at(190, 10, 12, 12), IMAGING)
        way = safe_way(plan.path[-1], IMAGING, IMAGING, 4)
        self.assertIsNotNone(way)
        np.testing.assert_allclose(way[-1], IMAGING)
        first = geo.tip_position(plan.path[-1] + (way[0] - plan.path[-1]) * 0.3, 4)
        self.assertLess(np.abs(first[:2] - (190, 10)).max(), 10)

    def test_way_back_from_beside_the_robot(self):
        """Where the camera had followed an object to the side: every later drive failed with "lift it first", and tidying up was over."""
        goal = np.array([521, 361, 310, 72, 515], float)
        for start in ((842, 359, 306, 120, 515), (865, 360, 306, 127, 515), (180, 359, 306, 120, 515)):
            way = safe_way(start, goal, IMAGING, 61)
            self.assertIsNotNone(way, start)
            np.testing.assert_allclose(way[-1], goal)
            self.assertEqual((way[0][0], way[0][2]), (start[0], start[2]))             # first up, then around
            self.assertGreater(geo.tip_position(way[0], 61)[2], geo.tip_position(np.array(start, float), 61)[2])


@unittest.skipIf(gw is None, 'ROS 2 is not sourced')
class Execution(unittest.TestCase):
    def make(self, grip=None, **kwargs):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        config = os.path.join(folder.name, 'config.json')
        with open(config, 'w') as f:
            json.dump({'imaging_pose': IMAGING, 'correction_mm': [0, 0, 0]}, f)
        self.arm, self.joints = FakeArm(**kwargs), FakeJoints()
        w = gw.GripWidget(self.arm, self.joints, config)
        w.image_pulses = np.array(IMAGING, float)
        w.plans = [w.plan(grip or grip_at(190, 10, 29, 29))]
        w.select.options = {'1': 0}
        w.select.value = 0
        return w

    def do(self, w, action, stop_after=None):
        w.run(action.__name__, action)
        if stop_after:
            time.sleep(stop_after)
            w.stop()
        self.assertTrue(w.busy.acquire(timeout=60))
        w.busy.release()
        return w.status.object

    def test_grip_put_down_and_back(self):
        w = self.make(object_width=29)
        text = self.do(w, w.grip)
        self.assertIn('Holding', text)
        self.assertGreater(self.arm.tip()[2], 25)
        # completely open all the way down
        first_low = next(i for i, (_, t) in enumerate(self.arm.log) if 1 in t and
                         geo.tip_position([t[i] for i in range(1, 6)], 21)[2] < 25)
        self.assertEqual([t[10] for _, t in self.arm.log[:first_low] if 10 in t][-1], geo.GRIPPER_OPEN)
        after = [t[10] for _, t in self.arm.log[first_low:] if 10 in t]
        self.assertGreater(after[0], geo.GRIPPER_OPEN)      # next gripper command: closing
        lowest = min((geo.tip_position([t[i] for i in range(1, 6)], 21)[2] for _, t in self.arm.log if 1 in t))
        self.assertGreater(lowest, geo.FLOOR_Z)
        # The slider keeps squeezing with a limit, it must not take over the position of the stopped fingers
        squeezing = geo.opening_to_pulse(29) + gw.ArmMover.SQUEEZE
        self.assertAlmostEqual(self.joints.shown[10], squeezing, delta=2)
        self.assertFalse(self.joints.paused)

        self.assertIn('put it down', self.do(w, w.go_above))
        self.do(w, w.go_imaging)
        self.assertAlmostEqual(self.joints.shown[10], squeezing, delta=2)
        self.assertLess(max(abs(self.arm.pos[i + 1] - IMAGING[i]) for i in range(5)), gw.GripWidget.LOW_OFF)   # sags a little
        self.assertEqual(self.arm.pos[10], geo.opening_to_pulse(29))      # still holding
        self.assertIn('Put down', self.do(w, w.put_down))
        self.assertEqual(self.arm.pos[10], geo.GRIPPER_OPEN)
        self.assertIsNone(w.held)

    def test_position_above_the_object(self):
        w = self.make()
        self.do(w, w.go_above)
        np.testing.assert_allclose(self.arm.tip(21)[:2], (190, 10), atol=2)
        before = self.arm.tip(21)
        w.run('nudge', lambda: w.nudge((0, 6, 0)))
        self.assertTrue(w.busy.acquire(timeout=30))
        w.busy.release()
        np.testing.assert_allclose(self.arm.tip(21) - before, (0, 6, 0), atol=1.5)
        with open(w.config_file) as f:
            self.assertEqual(json.load(f)['correction_mm'], [0, 6, 0])

    def test_gripper_opens_while_the_arm_stands_still(self):
        w = self.make()
        self.arm.pos[10] = 400.0       # closed a bit
        self.do(w, w.go_above)
        first_gripper = next(i for i, (_, t) in enumerate(self.arm.log) if 10 in t)
        first_arm = next(i for i, (_, t) in enumerate(self.arm.log) if 1 in t)
        self.assertLess(first_gripper, first_arm)       # no gripper current while the shoulder works
        last_gripper = max(i for i, (_, t) in enumerate(self.arm.log) if 10 in t)
        self.assertLess(last_gripper, first_arm)
        self.assertEqual(self.arm.pos[10], geo.GRIPPER_OPEN)

    def test_an_open_gripper_is_not_opened_again(self):
        w = self.make()
        self.arm.pos[10] = geo.GRIPPER_OPEN + 5.0       # reads a few steps off its command
        w.mover.start()
        w.open_gripper()
        self.assertFalse(self.arm.log)

    def test_settling_looks_once_if_the_arm_is_there(self):
        w = self.make()
        self.arm.pos.update({i + 1: float(v) for i, v in enumerate(IMAGING)})
        w.mover.start()
        reads = []
        original = self.arm.query_servo_positions
        self.arm.query_servo_positions = lambda ids, callback: (reads.append(ids), original(ids, callback))
        started = time.monotonic()
        w.mover.settle()
        self.assertEqual(len(reads), 1)
        self.assertLess(time.monotonic() - started, 0.4)

    def test_settling_corrects_the_sagging(self):
        w = self.make()
        w.mover.start()
        w.mover.move((521, 361, 330, 72, 515))     # the fake arm sags by a few steps
        w.mover.settle()
        self.assertLess(max(abs(self.arm.pos[i + 1] - (521, 361, 330, 72, 515)[i]) for i in range(5)), 2)
        self.assertGreater(abs(w.mover.sag).max(), 1)

    def test_a_servo_that_stops_a_little_early_is_nudged(self):
        goal = (521, 361, 330, 72, 515)
        for short, fails in ((24, False), (60, True)):
            w = self.make()
            w.mover.start()
            w.mover.move(goal)
            self.arm.pos[3] = 330.0 - short                  # stands there until the next command
            if fails:
                with self.assertRaisesRegex(Exception, 'Servo 3 is blocked'):
                    w.mover.settle(tolerance=8, correct=False, nudge=True)
            else:
                w.mover.settle(tolerance=8, correct=False, nudge=True)
                self.assertLess(abs(self.arm.pos[3] - 330), 8)
            self.arm.pos[3] = 330.0 - short
            with self.assertRaisesRegex(Exception, 'blocked'):          # as on the way down to an object
                w.mover.settle(tolerance=8, correct=False)

    def test_the_usual_sag_of_servo_3_is_not_blocked(self):
        w = self.make()
        w.mover.start()
        w.mover.move((521, 361, 330, 72, 515))
        self.arm.pos[3] = 330.0 - 16
        w.mover.settle(tolerance=8, correct=False)
        self.arm.pos[2] = 361.0 - 16                                # any other servo is
        with self.assertRaisesRegex(Exception, 'Servo 2 is blocked'):
            w.mover.settle(tolerance=8, correct=False)

    def test_never_sends_the_shoulder_past_its_end_stop(self):
        """The place and pose of 2026-12-28, 08:33: the arm was sent to 68 and stopped at 80."""
        beyond = np.array([531.0, 68.0, 490.0, 212.0, 492.0])
        tips, closing = geo.tip_position(beyond, 30), geo.gripper_pose(beyond)[:3, 1]
        tilts = [t for t in range(-10, 31, 5) if geo.solve(tips, closing, t, 30, IMAGING) is not None]
        self.assertTrue(tilts, 'another tilt gets there')
        for t in tilts:
            self.assertGreaterEqual(geo.solve(tips, closing, t, 30, IMAGING)[1], geo.SHOULDER_MIN)
        with mock.patch.object(geo, 'SHOULDER_MIN', geo.SERVO_MIN):
            self.assertTrue(any(geo.solve(tips, closing, t, 30, beyond)[1] < 80 for t in (0, 5)
                                if geo.solve(tips, closing, t, 30, beyond) is not None))

    def test_closing_fast_before_the_object(self):
        def closing_reads(expected):
            w = self.make(object_width=29)
            w.mover.start()
            w.mover.move_gripper(geo.GRIPPER_OPEN)
            reads = []
            original = self.arm.query_servo_positions
            self.arm.query_servo_positions = lambda ids, callback: (reads.append(ids), original(ids, callback))
            at, command = w.mover.close_gripper(geo.GRIPPER_CLOSED, expected)
            return len(reads), at
        slow, at_slow = closing_reads(None)
        fast, at_fast = closing_reads(geo.opening_to_pulse(29))
        self.assertLess(fast, slow)
        self.assertEqual(at_fast, at_slow)      # the object stops the fingers at the same place

    def test_timing_of_a_grip(self):
        w = self.make(object_width=29)
        self.do(w, w.grip)
        text = w.timing_text.object
        for part in ('servo read', 'settling', 'closing', 'arm moves'):
            self.assertIn(part, text)

    def test_nothing_gripped(self):
        w = self.make()
        self.assertIn('without resistance', self.do(w, w.grip))
        self.assertIn('without resistance', self.do(w, w.put_down))     # says why
        self.assertIsNone(w.held)
        self.assertGreater(self.arm.tip()[2], 25)

    def test_the_fingers_touch_each_other(self):
        """Recorded 33 times: they resist each other at 11 mm, which counted as held. The robot then drove off with nothing."""
        w = self.make(grip=grip_at(190, 10, 29, 31), object_width=11)
        w.lies_there = lambda plan: True
        self.assertIn('touch each other', self.do(w, w.grip))
        self.assertIsNone(w.held)
        self.assertEqual(self.arm.pos[10], geo.GRIPPER_OPEN)
        w = self.make(grip=grip_at(190, 10, 29, 26), object_width=17)              # this one really was held, often
        self.assertIn('Holding', self.do(w, w.grip))

    def test_slips_out_while_lifting(self):
        w = self.make(grip=grip_at(190, 10, 29, 13), object_width=18)              # the pen: 18, then 10 mm
        w.lies_there = lambda plan: True
        up = w.go_up

        def slips(plan, settle=True):
            self.arm.object_width = 10
            w.mover.move_gripper(w.mover.hold)
            up(plan, settle)
        w.go_up = slips
        self.assertIn('still lies there', self.do(w, w.grip))
        self.assertIsNone(w.held)

    def test_other_width_than_expected(self):
        # Measured on the robot: 31 mm instead of 23. Thinner than expected has to be noticed as well
        for real in (31, 12):
            w = self.make(grip=grip_at(190, 10, 29, 23), object_width=real)
            self.assertIn('Holding', self.do(w, w.grip))
            self.assertIn('Put down', self.do(w, w.put_down))

    def test_put_down_turned(self):
        for angle in (0, 45, 90, 150):
            w = self.make(grip=grip_at(210, 10, 29, 29), object_width=29)
            self.assertIn('Holding', self.do(w, w.grip))
            w.put_angle.value = angle
            self.assertIn(f'Put down at {angle}°', self.do(w, w.put_down))
            q = w.mover.arm
            closing = geo.gripper_pose(q)[:3, 1]
            off = (math.degrees(math.atan2(closing[1], closing[0])) - angle + 90) % 180 - 90     # 179.999 is 0
            self.assertLess(abs(off), 1.5)
            np.testing.assert_allclose(geo.tip_position(w.plans[0].path[1], 29)[:2],
                                       geo.tip_position(np.linspace(*w.plans[0].path, 2)[1], 29)[:2], atol=0.1)

    def test_put_down_turns_the_wrist_the_short_way(self):
        # gripped closing nearly forward / back, put down 20 or 30 degrees further: not half a turn the other way
        for grip_deg, put_deg in ((10, 170), (170, 10), (80, 100), (100, 80)):
            w = self.make(grip=grip_at(210, 10, 29, 29, closing_deg=grip_deg), object_width=29)
            self.assertIn('Holding', self.do(w, w.grip))
            before = w.mover.arm[4]
            w.put_angle.value = put_deg
            self.assertIn(f'Put down at {put_deg}', self.do(w, w.put_down))
            self.assertLess(abs(w.mover.arm[4] - before), 40 / geo.DEG_PER_PULSE, (grip_deg, put_deg))

    def test_put_down_turned_refused_near_the_robot(self):
        w = self.make(object_width=29)          # 190 mm in front: the rear finger would touch the robot at 0°
        self.do(w, w.grip)
        w.put_angle.value = 0
        self.assertIn('touches the robot', self.do(w, w.put_down))
        self.assertIsNotNone(w.held)

    def test_opened_with_the_slider(self):
        w = self.make(object_width=29)
        self.do(w, w.grip)
        self.arm.pos[10] = 300
        self.assertIn('was opened', self.do(w, w.put_down))

    def test_blocked_on_the_way_down(self):
        w = self.make(blocked_below=8)
        self.assertIn('blocked', self.do(w, w.grip))
        self.assertGreater(self.arm.tip()[2], 25)

    def test_stop(self):
        w = self.make(object_width=29)
        text = self.do(w, w.grip, stop_after=1.0)
        self.assertIn('Stopped', text)
        self.assertLess(self.arm.log[-1][0] - self.arm.log[0][0], 1.4)
        count = len(self.arm.log)
        time.sleep(0.5)
        self.assertEqual(len(self.arm.log), count)

    def test_not_after_driving(self):
        w = self.make()
        w.driven = True
        self.assertIn('driven', self.do(w, w.grip))
        self.assertFalse(self.arm.log)

    def steps(self):
        arm = [t for _, t in self.arm.log if 1 in t]
        return [max(abs(a[i] - b[i]) for i in range(1, 6)) for a, b in zip(arm, arm[1:])]

    def test_arm_moves_smoothly(self):
        w = self.make(object_width=29)
        self.do(w, w.grip)
        steps = self.steps()
        limits = gw.ArmMover.FREE
        # largest step of one command: cruise speed (plus the sagging corrections and the bit of the fake servos)
        self.assertLess(max(steps), limits.v_max * gw.ArmMover.PERIOD + 6)
        # no sudden change from one step to the next
        self.assertLess(max(abs(a - b) for a, b in zip(steps, steps[1:])), limits.a_max * gw.ArmMover.PERIOD ** 2 * 3 + 3)

    def test_long_move_to_above_the_object_is_not_sudden(self):
        w = self.make()
        self.do(w, w.go_above)
        steps = self.steps()
        self.assertLess(max(steps), gw.ArmMover.FREE.v_max * gw.ArmMover.PERIOD + 3)
        self.assertLess(steps[-1], 4)           # arrives slowly

    def test_grip_does_not_stop_above_the_object(self):
        w = self.make(object_width=29)
        above, grip = w.plans[0].path
        self.do(w, w.grip)
        arm = [t for _, t in self.arm.log if 1 in t]
        low = next(i for i, t in enumerate(arm) if abs(t[2] - grip[1]) < 30 and abs(t[4] - grip[3]) < 30)
        near = [t for t in arm[:low] if max(abs(t[i + 1] - above[i]) for i in range(5)) < 4]
        self.assertLessEqual(len(near), 2)       # passes by the pose above the object, does not rest there

    def test_grip_settles_once_on_the_way_down(self):
        w = self.make(object_width=29)
        w.mover.timing.reset()
        self.do(w, w.grip)
        self.assertEqual(w.mover.timing.stats['settling'][0], 1)


if __name__ == '__main__':
    unittest.main()
