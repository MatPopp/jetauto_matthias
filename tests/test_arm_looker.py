"""The arm keeps the camera on an object ("Look Here"): the aiming geometry, and the smooth motion of the servos.
A fake arm that records the commands; nothing real moves."""
import math
import os
import sys
import threading
import time
import types
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', 'scripts'))
from test_click_target import K
import arm_geometry as geo
import click_target
import object_tracker as ot

REFERENCE = np.array([521, 361, 310, 72, 515.])
FLOOR_SPOT = click_target.locate(K[0, 2], K[1, 2], None, K, REFERENCE).point     # where the imaging position looks


def centre_error(q, point):
    pose = geo.camera_pose(np.concatenate([q, [500.0]]))
    c = pose[:3, :3].T @ (np.asarray(point, float) - pose[:3, 3])
    return math.hypot(K[0, 0] * c[0] / c[2], K[1, 1] * c[1] / c[2])


class LookAt(unittest.TestCase):
    def test_a_point_where_the_imaging_position_looks_gives_the_imaging_position(self):
        q, error = geo.look_at(FLOOR_SPOT, K, REFERENCE)
        self.assertLess(np.abs(q - REFERENCE[:4]).max(), 1.5)
        self.assertLess(error, 0.5)

    def test_any_point_ahead_ends_in_the_image_centre_without_collision(self):
        for x, y in ((150, 0), (300, 0), (500, 100), (1000, -300), (2000, 0), (250, 250), (0, 400), (300, -300)):
            point = (x, y, 0.0)
            q, error = geo.look_at(point, K, REFERENCE)
            self.assertLess(error, 1.0, point)
            self.assertLess(centre_error(q, point), 1.0, point)
            self.assertIsNone(geo.collision(np.concatenate([q, [515.0]])), point)
            self.assertTrue(((q >= geo.SERVO_MIN) & (q <= geo.SERVO_MAX)).all())

    def test_height_of_the_camera_stays_in_reach(self):
        heights = [geo.camera_pose(np.concatenate([geo.look_at((x, 0, 0.0), K, REFERENCE)[0], [500.0]]))[2, 3]
                   for x in (200, 500, 1500)]
        self.assertLess(max(heights) - min(heights), 150.0)

    def test_the_pose_changes_smoothly_with_the_point(self):
        q, last = None, None
        for x in range(150, 1500, 10):
            q, _ = geo.look_at((x, 50.0, 0.0), K, REFERENCE, start=q)
            if last is not None:
                self.assertLess(np.abs(q - last).max(), 15.0, x)
            last = q

    def test_the_same_pose_from_any_starting_point(self):
        a, _ = geo.look_at((600, 100, 0.0), K, REFERENCE)
        b, _ = geo.look_at((600, 100, 0.0), K, REFERENCE, start=(700, 400, 400, 200))
        self.assertLess(np.abs(a - b).max(), 3.0)

    def test_behind_the_robot_cannot_be_aimed_at(self):
        _, error = geo.look_at((-300, 0, 0.0), K, REFERENCE)
        self.assertGreater(error, 100)


try:
    import arm_looker
except ImportError:
    arm_looker = None


class FakeNode:
    def __init__(self):
        self.pos = {i + 1: float(p) for i, p in enumerate(REFERENCE)}
        self.sent = []                              # (time, {servo: pulse})
        self.errors = []

    def query_servo_positions(self, ids, callback):
        state = [types.SimpleNamespace(position=[int(round(self.pos[i]))]) for i in ids]
        reply = types.SimpleNamespace(success=True, state=state)
        threading.Thread(target=callback, args=(types.SimpleNamespace(result=lambda: reply),)).start()

    def send_servos(self, duration, tuples):
        for i, p in tuples:
            self.pos[i] = float(p)
        self.sent.append((time.monotonic(), dict(tuples)))

    def get_logger(self):
        return types.SimpleNamespace(error=lambda text, **k: self.errors.append(text))


class FakeJoints:
    def __init__(self):
        self.paused, self.interrupt, self.resumed = False, None, None

    def pause(self):
        self.paused = True

    def resume(self, targets):
        self.paused, self.resumed = False, targets


class FakeFollower:
    def __init__(self, point_world=None):
        self.pose = ot.OdomPose(0, 0, 0)
        self.K = K
        self.target = ot.Target(FLOOR_SPOT, self.pose) if point_world is None else ot.Target(point_world, self.pose)


@unittest.skipIf(arm_looker is None, 'ROS 2 is not sourced')
class Looker(unittest.TestCase):
    def setUp(self):
        self.node, self.joints, self.follower = FakeNode(), FakeJoints(), FakeFollower((600.0, 100.0, 0.0))
        self.grip = types.SimpleNamespace(busy=threading.Lock())
        self.looker = arm_looker.ArmLooker(self.node, self.joints, self.follower, REFERENCE, self.grip)
        self.ended = []
        self.looker.on_end = self.ended.append

    def tearDown(self):
        self.looker.stop()

    def positions(self):
        return np.array([[s[i] for i in (1, 2, 3, 4)] for _, s in self.node.sent], float)

    def test_the_arm_turns_to_the_object_smoothly(self):
        self.looker.start()
        time.sleep(0.15)
        self.assertTrue(self.joints.paused)
        self.assertIsNotNone(self.joints.interrupt)
        time.sleep(3.5)
        goal, _ = geo.look_at(self.follower.target.in_base(self.follower.pose), K, REFERENCE)
        self.assertLess(np.abs(self.positions()[-1] - goal).max(), 2.0)
        p = self.positions()
        self.assertLessEqual(np.abs(np.diff(p, axis=0)).max(), arm_looker.ArmLooker.SPEED * 0.1 * 1.5 + 1)
        # no jerk: the change of the steps is limited by the acceleration
        steps = np.diff(p, axis=0)
        self.assertLess(np.abs(np.diff(steps, axis=0)).max(), 28.0)
        self.assertIn('looks at the object', self.looker.text)

    def test_no_overshoot_when_turning_far(self):
        """Big turns from the imaging position: no servo goes beyond its goal (the commands and a servo that lags)."""
        for world in ((300.0, -500.0, -25.0), (900.0, 400.0, -25.0), (200.0, 600.0, -25.0)):
            self.setUp()
            self.follower.target = ot.Target(world, self.follower.pose)
            goal, _ = geo.look_at(self.follower.target.in_base(self.follower.pose), K, REFERENCE)
            self.looker.start()
            time.sleep(0.3)
            self.assertFalse(self.looker.settled)           # still on its way
            time.sleep(3.2)
            self.assertTrue(self.looker.settled)
            self.looker.stop()
            p = self.positions()
            self.assertLess(np.abs(p[-1] - goal).max(), 1.5, world)
            direction = np.sign(goal - REFERENCE[:4])
            beyond = ((p - goal) * direction).max(axis=0)                    # > 0: past the goal
            self.assertLessEqual(beyond.max(), 1.0, (world, beyond))
            # a servo that follows the commands with a delay of 0.1 s does not go past either
            lagged, x = [], p[0]
            for command in p:
                x = x + (command - x) * (0.1 / (0.1 + 0.1))
                lagged.append(x)
            beyond = ((np.array(lagged) - goal) * direction).max(axis=0)
            self.assertLessEqual(beyond.max(), 1.0, (world, beyond))
            # the start is soft: the first steps are small
            self.assertLess(np.abs(np.diff(p, axis=0, n=2)).max(), 28.0, world)     # no jerk (the commands run 0.12 s ahead of the servos)
            self.tearDown()

    def test_the_object_stays_near_the_image_centre_while_the_chassis_turns_and_drives(self):
        """The chassis turns at 0.6 rad/s and drives at 0.2 m/s (odometry reports it); the servos arrive 0.12 s late."""
        world = (700.0, 300.0, -25.0)
        self.follower.target = ot.Target(world, self.follower.pose)
        self.follower.twist = (0.0, 0.0, 0.0)
        self.looker.start()
        time.sleep(2.5)                                           # settled on the object
        errors, lagged, last_cmd, t0, last = [], None, None, time.monotonic(), time.monotonic()
        rate, speed = 0.6, 200.0
        yaw = 0.0
        px = py = 0.0
        while time.monotonic() - t0 < 1.6:
            time.sleep(0.02)
            now = time.monotonic()
            dt, last = now - last, now
            yaw += rate * dt
            px += speed * math.cos(yaw) * dt
            py += speed * math.sin(yaw) * dt
            self.follower.twist = (speed, 0.0, rate)
            self.follower.pose = ot.OdomPose(px, py, yaw)
            cmd = np.array([self.node.pos[i] for i in (1, 2, 3, 4)], float)
            lagged = cmd if lagged is None else lagged + (cmd - lagged) * (1 - math.exp(-dt / 0.12))
            if now - t0 > 0.6:                                    # after the start-up
                point = self.follower.target.in_base(self.follower.pose)
                errors.append(centre_error(lagged, point))
        self.assertLess(max(errors), 45.0, 'the object leaves the middle of the image (pixels)')
        self.assertLess(np.mean(errors), 20.0)

    def test_follows_a_moving_target_and_never_sends_servo_5(self):
        self.looker.start()
        time.sleep(0.8)
        self.follower.pose = ot.OdomPose(300, 100, 0.4)             # the robot drove
        time.sleep(3.5)
        goal, _ = geo.look_at(self.follower.target.in_base(self.follower.pose), K, REFERENCE)
        self.assertLess(np.abs(self.positions()[-1] - goal).max(), 2.0)
        self.assertTrue(all(set(s) == {1, 2, 3, 4} for _, s in self.node.sent))

    def test_stop_hands_the_arm_back_with_the_positions(self):
        self.looker.start()
        time.sleep(0.6)
        self.looker.stop('stopped')
        self.assertFalse(self.joints.paused)
        self.assertEqual(set(self.joints.resumed), {1, 2, 3, 4})
        self.assertIsNone(self.joints.interrupt)
        self.assertEqual(self.ended, ['stopped'])
        n = len(self.node.sent)
        time.sleep(0.4)
        self.assertEqual(len(self.node.sent), n)

    def test_input_of_the_user_ends_it(self):
        self.looker.start()
        time.sleep(0.4)
        self.joints.interrupt()
        time.sleep(0.5)
        self.assertFalse(self.looker.running)
        self.assertIn('by hand', self.ended[0])

    def test_refused_when_the_arm_is_busy_or_the_place_is_unknown(self):
        self.grip.busy.acquire()
        with self.assertRaises(RuntimeError):
            self.looker.start()
        self.grip.busy.release()
        self.follower.target = None
        with self.assertRaises(RuntimeError):
            self.looker.start()

    def test_an_object_behind_the_robot_does_not_throw_the_arm_around(self):
        self.follower.target = ot.Target((-300.0, 0.0, 0.0), self.follower.pose)
        self.looker.start()
        time.sleep(1.0)
        self.assertIn('cannot aim', self.looker.text)
        p = self.positions()
        if len(p):
            self.assertIsNone(geo.collision(np.concatenate([p[-1], [515.0]])))

    def test_aiming_beyond_the_object_ends_in_the_imaging_position_at_the_goal_of_move_here(self):
        import approach as ap
        self.follower.target = ot.Target((ap.GOAL[0] * 1000, ap.GOAL[1] * 1000, geo.FLOOR_Z), self.follower.pose)
        self.looker.beyond = 10.0
        self.node.pos = {i + 1: float(p) + 25 for i, p in enumerate(REFERENCE)}      # start somewhere else
        self.looker.start()
        time.sleep(3.5)
        self.assertLess(np.abs(self.positions()[-1] - REFERENCE[:4]).max(), 3.0)

    def test_a_lost_target_holds_the_arm(self):
        self.looker.start()
        time.sleep(4.0)
        self.follower.target = None
        time.sleep(0.5)
        self.assertIn('does not know', self.looker.text)
        time.sleep(0.5)                                              # settles at the old goal and stays
        n = len(self.node.sent)
        time.sleep(0.6)
        self.assertLessEqual(len(self.node.sent) - n, 1)


if __name__ == '__main__':
    unittest.main()
