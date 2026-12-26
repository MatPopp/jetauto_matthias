""""Put down here" with a simulated robot. Nothing real is moved or read."""
import math
import threading
import types
import unittest

import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.mover import Refused
from jetauto_panel.drive import navigate
from jetauto_panel.grip.plan import GripPlan, plan_place
from jetauto_panel.grip.put_here import PutHere, check_spot
from jetauto_panel.tracking import click_target
from jetauto_panel.tracking import object_tracker as tracking

from helpers import IMAGING

DT = 0.05


def box(x0, x1, y0, y1):
    """Points around a box, odom frame, metres."""
    xs, ys = np.arange(x0, x1 + 1e-9, 0.02), np.arange(y0, y1 + 1e-9, 0.02)
    return np.array([(x, y) for x in xs for y in (y0, y1)] + [(x, y) for x in (x0, x1) for y in ys])


def drive(spot, obstacles=np.zeros((0, 2)), pose=(0.0, 0.0, 0.0), seconds=90):
    """(command, poses, commands): the chassis follows 0.2 s late, the lidar sees 2.5 m."""
    navigator, pose = navigate.Navigator(), np.array(pose, float)
    poses, commands, late = [pose.copy()], [], [(0.0, 0.0, 0.0)] * 4
    for step in range(int(seconds / DT)):
        points = navigate.to_base(obstacles, pose) if len(obstacles) else obstacles
        if len(points):
            points = points[np.hypot(*points.T) < 2.5]
        command = navigator.step(DT, pose, spot, points, 0.0, step * DT)
        if command.done:
            return command, np.array(poses), commands
        commands.append((command.vx, command.vy, command.wz))
        late.append(commands[-1])
        vx, vy, wz = late.pop(0)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose += (DT * (c * vx - s * vy), DT * (s * vx + c * vy), DT * wz)
        poses.append(pose.copy())
    raise AssertionError(f'still driving: {command.text}, at {pose}')


class Navigate(unittest.TestCase):
    def arrived(self, command, poses, spot):
        self.assertTrue(command.ok, command.text)
        target = navigate.to_base(spot, poses[-1])[0]
        self.assertLess(math.dist(target, navigate.ap.GOAL), 0.05, target)

    def test_straight_and_behind(self):
        for spot in ((1.2, 0.0), (0.5, 0.6), (-1.0, 0.2), (0.3, -0.9)):
            command, poses, commands = drive(spot)
            self.arrived(command, poses, spot)
            self.assertGreater(min(c[0] for c in commands), -0.02, spot)        # never backwards

    def test_around_a_box(self):
        obstacles = box(0.6, 0.8, -0.3, 0.3)
        command, poses, _ = drive((1.5, 0.0), obstacles)
        self.arrived(command, poses, (1.5, 0.0))
        nearest = min(np.hypot(*(obstacles - p[:2]).T).min() for p in poses)
        self.assertGreater(nearest, 0.15)
        self.assertGreater(np.abs(poses[:, 1]).max(), 0.4)                      # it went around

    def test_through_a_gap(self):
        obstacles = np.vstack([box(0.7, 0.75, -1.2, -0.25), box(0.7, 0.75, 0.3, 1.2)])
        command, poses, _ = drive((1.4, 0.3), obstacles)
        self.arrived(command, poses, (1.4, 0.3))

    def test_spot_near_a_wall(self):
        wall = box(1.3, 1.32, -1.0, 1.0)
        command, poses, _ = drive((1.18, 0.0), wall)
        self.arrived(command, poses, (1.18, 0.0))

    def test_no_way(self):
        walls = np.vstack([box(0.5, 0.55, -1.5, 1.5), box(-1.5, 0.5, -1.5, -1.45), box(-1.5, 0.5, 1.45, 1.5),
                           box(-1.5, -1.45, -1.5, 1.5)])
        command, poses, _ = drive((1.5, 0.0), walls)
        self.assertFalse(command.ok)
        self.assertIn('no free way', command.text)
        self.assertLess(poses[:, 0].max(), 0.35)

    def test_something_stands_at_the_spot_or_no_lidar(self):
        command, *_ = drive((1.0, 0.0), box(1.0, 1.1, -0.05, 0.05))
        self.assertIn('stands at the spot', command.text)
        command = navigate.Navigator().step(DT, (0, 0, 0), (1, 0), None, 0.0, 0.0)
        self.assertTrue(command.done and not command.ok)


def held():
    """A 30 x 30 mm thing gripped on the floor 23 cm ahead."""
    z = geo.FLOOR_Z
    return GripPlan({'width': 30.0}, top=(230.0, 0.0, z + 30), target=(230.0, 0.0, z + 15), closing_deg=90.0,
                    path=[list(IMAGING), list(IMAGING)], close_pulse=500)


class Place(unittest.TestCase):
    def test_where_the_arm_reaches(self):
        for xy in ((200, 0), (240, 50), (230, -50)):
            plan = plan_place(held(), xy)
            self.assertEqual(plan.problem, '', xy)
            tip = geo.tip_position(plan.path[1], 30.0)
            np.testing.assert_allclose(tip, (*xy, geo.FLOOR_Z + 15), atol=3)

    def test_out_of_reach(self):
        self.assertTrue(plan_place(held(), (600, 0)).problem)

    def test_spot_must_be_on_the_floor(self):
        floor = geo.FLOOR_Z
        check_spot(click_target.Spot((1, 1), click_target.DEPTH, (900, 0, floor + 10)), floor)
        check_spot(click_target.Spot((1, 1), click_target.FLOOR, (200, 0, floor)), floor)
        for spot in (click_target.Spot((1, 1), click_target.DEPTH, (900, 0, floor + 200)),
                     click_target.Spot((1, 1), click_target.NONE),
                     click_target.Spot((1, 1), click_target.FLOOR, (4000, 0, floor))):
            with self.assertRaises(Refused):
                check_spot(spot, floor)


class Mover:
    arm, gripper = np.array(IMAGING, float), 450.0

    def __init__(self):
        self.stop_event = threading.Event()

    def start(self):
        pass

    def wait(self, *args):
        pass

    def check_stop(self):
        pass


class Grip:
    """GripWidget, as far as PutHere uses it. run() works at once."""

    def __init__(self):
        self.held, self.mover, self.empty_reason = held(), Mover(), 'nothing gripped'
        self.config = {'correction_mm': [0, 0, 0], 'imaging_pose': list(IMAGING)}
        self.joints = types.SimpleNamespace(pause=lambda: None)
        self.put_angle = types.SimpleNamespace(value=None)
        self.done, self.travelled = [], []

    floor_z = staticmethod(lambda: geo.FLOOR_Z)
    is_holding = lambda self: self.held is not None
    travel = lambda self, goal, opening, exact=True: self.travelled.append(goal)
    set_down = lambda self, plan: self.done.append(plan)

    def run(self, name, action):
        try:
            action()
        except Exception:
            pass
        return True


class Sequence(unittest.TestCase):
    def make(self, ok=True, reason='Arrived'):
        self.grip = Grip()
        self.log = []
        self.odometry = types.SimpleNamespace(pose=tracking.OdomPose(0.0, 0.0, 0.0), K=None,
                                              aim_at=lambda target: self.log.append('aim'),
                                              stop=lambda: self.log.append('forget'))
        looker = types.SimpleNamespace(on_end=None, start=lambda inside_grip: self.log.append('look'),
                                       stop=lambda reason: self.log.append('look ends'))
        self.drives = []

        def go(spot, cancelled, say):
            self.log.append('drive')
            self.drives.append(spot)
            if ok:          # stands before the spot now
                self.odometry.pose = tracking.OdomPose(spot[0] * 1000 - navigate.ap.GOAL[0] * 1000,
                                                       spot[1] * 1000 - navigate.ap.GOAL[1] * 1000, 0.0)
            return ok, reason
        self.put = PutHere(self.grip, types.SimpleNamespace(drive=go), self.odometry, looker)

    def spot(self, x, y=0.0):
        return click_target.Spot((320, 200), click_target.FLOOR, (x, y, geo.FLOOR_Z))

    def test_within_reach_it_does_not_drive(self):
        self.make()
        self.put.start(self.spot(230, 40))
        self.assertEqual((self.drives, self.grip.travelled), ([], []))
        self.assertEqual(self.grip.done[0].target[:2], (230, 40))
        self.assertEqual(self.put.last_text, 'put down at the spot')

    def test_far_spot_look_and_drive_then_put(self):
        self.make()
        self.put.start(self.spot(1000, 200))
        self.assertEqual(self.drives, [(1.0, 0.2)])
        self.assertEqual(self.grip.travelled, [])                       # no detour over the imaging position
        self.assertEqual(self.log, ['aim', 'look', 'drive', 'look ends', 'forget'])
        np.testing.assert_allclose(self.grip.done[0].target[:2], np.array(navigate.ap.GOAL) * 1000, atol=1e-6)

    def test_drive_fails(self):
        self.make(ok=False, reason='Stopped: there is no free way to the spot')
        self.put.start(self.spot(1000))
        self.assertEqual(self.grip.done, [])
        self.assertIn('no free way', self.put.last_text)
        self.assertFalse(self.put.taken_over)

    def test_refused_at_the_start(self):
        self.make()
        self.grip.held = None
        with self.assertRaises(Refused):
            self.put.start(self.spot(230))


if __name__ == '__main__':
    unittest.main()
