"""Putting the held object into a container (grip/put_into.py) with a simulated arm. Nothing real is moved."""
import json
import math
import os
import tempfile
import time
import types
import unittest

import numpy as np

from helpers import FakeArm, FakeDriveNode, FakeDriveWidget, FakeJoints, IMAGING, K, grip_at, render_solids, fast_clock
from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.mover import Refused
from jetauto_panel.grip.container import NoRim, Rim
from jetauto_panel.grip.plan import _held_object, plan_grip, plan_let_go_here, plan_put_into, reach_of_rim
from jetauto_panel.grip.put_into import PutInto, TOO_FAR
from jetauto_panel.tracking.click_target import DEPTH, Spot
from jetauto_panel.tracking.object_tracker import OdomPose

try:
    from jetauto_panel.drive.spot_driver import SpotDriver
    from jetauto_panel.grip import grip_widget as gw
except ImportError:
    gw = None

RAISED = (500, 620, 250, 200, 515)


setUpModule, tearDownModule = fast_clock(2.0)     # tight checks of the motion


def container(distance, height, opening=None, width=None, inside=0.0, turned=0.0):
    half = (width or 240) / 2
    rim = Rim(height, height, (distance, 0.0), 0.0, opening, inside if opening else None,
              line=tuple((distance, y, height) for y in np.linspace(half, -half, 9)),
              ends=(half, half) if width else (None, None))
    return rim.moved(math.radians(turned))


def deepest_in_the_walls(points, distance, height, opening, width):
    """How far (mm) the points are inside the front, back and side walls of a box with walls outside the opening."""
    x, y, z = points[:, 0] - distance, np.abs(points[:, 1]), points[:, 2] - geo.FLOOR_Z
    in_front = (np.abs(x) < 3) & (y < width / 2)
    in_back = (np.abs(x - opening) < 3) & (y < width / 2)
    in_side = (np.abs(y - width / 2) < 3) & (x > 0) & (x < opening)
    hit = (in_front | in_back | in_side) & (z < height)
    return float((height - z[hit]).max()) if hit.any() else 0.0


def held_object():
    return plan_grip(grip_at(200, 10, 40, 30), IMAGING)


class Obstacle(unittest.TestCase):
    def test_touches(self):
        rim = container(300, 100, opening=150, width=200, inside=20, turned=30)
        at = lambda inwards, sidewards, height: rim.touches(np.array([[*rim.place(inwards, sidewards), geo.FLOOR_Z + height]]))
        for inside, place in ((False, (-20, 0, 50)), (True, (0, 0, 50)), (False, (0, 0, 115)), (False, (75, 0, 50)),
                              (True, (75, 0, 25)), (True, (145, 0, 50)), (True, (75, 95, 50)), (False, (75, 95, 115))):
            self.assertEqual(at(*place), inside, place)

    def test_behind_an_edge(self):
        rim = container(300, 100)
        self.assertFalse(rim.touches(np.array([[400, 0, geo.FLOOR_Z + 15.0]])))
        self.assertTrue(rim.touches(np.array([[400, 0, geo.FLOOR_Z + 5.0]])))

    def test_sidewards(self):
        rim = container(300, 100, opening=150, width=300)
        self.assertEqual(rim.sidewards(), 0)
        rim.ends = (20, None)
        self.assertEqual(rim.sidewards(), -40)
        rim.ends = (20, 80)                                     # narrow: the middle
        self.assertEqual(rim.sidewards(), -30)


class Plan(unittest.TestCase):
    def test_bowl_into_the_middle_and_low(self):
        rim = container(210, 65, opening=126, width=130, inside=15)
        plan = plan_put_into(held_object(), rim, IMAGING)
        self.assertEqual(plan.problem, '')
        self.assertTrue(plan.reaches_middle)
        above, release = (geo.tip_position(q, 30) for q in plan.path)
        np.testing.assert_allclose(release[:2], (273, 0), atol=2)
        self.assertLess(release[2], above[2] - 10)
        self.assertLessEqual(plan.tilt, 45)

    def test_tall_box_from_a_raised_arm(self):
        plan = plan_put_into(held_object(), container(210, 212, opening=250, width=240, inside=100), RAISED)
        self.assertEqual(plan.problem, '')
        self.assertGreater(plan.tilt, 45)

    def test_correction_moves_everything(self):
        rim = container(210, 65, opening=126, width=130, inside=15)
        plan = plan_put_into(held_object(), rim, IMAGING, (14, 6, 6))
        np.testing.assert_allclose(geo.tip_position(plan.path[1], 30)[:2], (287, 6), atol=2)

    def test_refused(self):
        self.assertTrue(plan_put_into(held_object(), container(210, 300), RAISED).problem)
        self.assertTrue(plan_put_into(held_object(), container(600, 65, 126), IMAGING).problem)

    def test_already_over_a_high_basket(self):
        """Servos read from the robot when it refused, 25 mm short of where it wanted to stand."""
        now, correction = np.array((504, 460, 428, 175, 142.0)), (14, 6, 6)
        basket = container(205, 285, opening=250, inside=100)
        self.assertTrue(plan_put_into(held_object(), basket, now, correction).problem)
        plan = plan_let_go_here(held_object(), basket, now, correction)
        self.assertEqual(plan.problem, '')
        np.testing.assert_allclose(plan.path[0], now)
        self.assertLessEqual(geo.tip_position(plan.path[1], 30)[2], geo.tip_position(now, 30)[2] + 0.1)
        for elsewhere in (container(250, 285, opening=250), container(205, 330, opening=250), container(100, 100, opening=140),
                          container(205, 285, opening=250, width=240).moved(shift=(0, 200))):
            self.assertIsNone(plan_let_go_here(held_object(), elsewhere, now, correction))

    def test_reach_text(self):
        self.assertIn('within reach of the arm', reach_of_rim(None, container(210, 65, 126, 130), IMAGING))
        self.assertIn('after driving there', reach_of_rim(held_object(), container(700, 65, 126, 130), IMAGING))
        self.assertIn('wherever', reach_of_rim(None, container(600, 300), IMAGING))


class TooFar(unittest.TestCase):
    def test_what_is_not_asked_is_never_within_reach(self):
        for high in (20, 130, 240):
            for distance in (TOO_FAR - 40, TOO_FAR):
                rim = container(distance, high, opening=150, width=240)
                for now in (IMAGING, np.array([500, 600, 120, 265, 330.0])):
                    self.assertTrue(plan_put_into(held_object(), rim, now, with_way=False).problem, (high, distance))

    def test_a_click_on_the_far_corner_of_a_near_container(self):
        def asked(rim):
            put = PutInto.__new__(PutInto)
            put.rim_now = lambda: rim
            return not put.surely_too_far(None)
        # clicked 30 cm beside the middle of the front, which is 26 cm before the robot
        corner = Rim(100, 100, (260.0, 300.0), 0.0, 150, 0.0,
                     line=tuple((260.0, y, 100) for y in np.linspace(320, -320, 9)), ends=(20.0, 620.0))
        self.assertGreater(corner.distance, TOO_FAR)
        place = corner.place(0.0, corner.sidewards())
        self.assertEqual(asked(corner), math.hypot(*place) <= TOO_FAR)
        self.assertTrue(asked(corner), place)
        self.assertFalse(asked(container(400, 100, opening=150, width=240)))


class Simulation(unittest.TestCase):
    def make(self, pose=IMAGING):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        config = os.path.join(folder.name, 'config.json')
        with open(config, 'w') as f:
            json.dump({'imaging_pose': IMAGING, 'correction_mm': [0, 0, 0]}, f)
        self.arm = FakeArm(start=pose, object_width=30)
        self.grip = gw.GripWidget(self.arm, FakeJoints(), config)
        self.grip.held, self.grip.held_opening = held_object(), 30.0
        self.arm.pos[10] = float(geo.opening_to_pulse(30))
        self.grip.mover.hold = self.arm.pos[10] + 90
        self.odometry = types.SimpleNamespace(pose=OdomPose(100.0, 50.0, 0.3), K=None)
        self.backed, self.blocked_behind = [], False

        def straight(distance, cancelled, say, quick):
            self.backed.append(distance)
            return (False, 'something is behind the robot') if self.blocked_behind else (True, 'Arrived')
        self.put = PutInto(self.grip, types.SimpleNamespace(straight=straight), self.odometry, None)
        self.said = []
        self.put.on_text = self.said.append
        self.poses = []                                       # (servos 1 - 5, still holding)
        send = self.arm.send_servos

        def record(duration, targets):
            send(duration, targets)
            self.poses.append((np.array([self.arm.pos[i] for i in range(1, 6)]), self.grip.held is not None))
        self.arm.send_servos = record

    def spot(self, rim):
        return Spot((320, 200), DEPTH, (*getattr(rim, 'point', (300, 0)), 0.0), rim=rim)

    def finish(self):
        self.assertTrue(self.grip.busy.acquire(timeout=60))
        self.grip.busy.release()


@unittest.skipIf(gw is None, 'ROS 2 is not sourced')
class StandingInFront(Simulation):
    def check(self, pose, box):
        self.make(pose)
        distance, height, opening, width = box
        self.put.start(self.spot(container(distance, height, opening, width, inside=15)))
        self.finish()
        self.assertEqual(self.put.last_text, PutInto.DONE, self.said)
        self.assertIsNone(self.grip.held)
        self.assertEqual(self.arm.pos[10], geo.GRIPPER_OPEN)
        end = geo.tip_position(self.poses[-1][0], 30)                              # it stays up there
        self.assertGreater(end[2] - geo.FLOOR_Z, height + 10)
        self.assertGreater(end[0], distance)
        self.assertEqual(len(self.backed), 1)
        self.assertLessEqual(end[0] + 1000 * self.backed[0], distance - 40)      # backed off: out over the rim
        self.assertLessEqual(self.backed[0], -0.10)
        thing = _held_object(held_object(), 30, held_object().target[2] - geo.FLOOR_Z)
        for q, holding in self.poses:
            points = geo.outline(q)
            if holding:
                points = np.concatenate([points, (thing @ geo.gripper_pose(q).T)[:, :3]])
            self.assertEqual(deepest_in_the_walls(points, *box), 0.0, q)
        released = next(q for q, holding in self.poses if not holding)
        tip = geo.tip_position(released, 30)
        self.assertTrue(distance + 25 < tip[0] < distance + opening - 25, tip)

    def test_bowl(self):
        self.check(IMAGING, (215, 65, 126, 130))

    def test_small_box(self):
        self.check(RAISED, (210, 115, 158, 220))

    def test_tall_box(self):
        self.check(RAISED, (210, 212, 250, 240))

    def test_goes_back_the_way_it_came_if_something_is_behind(self):
        self.make()
        self.blocked_behind = True
        self.put.start(self.spot(container(215, 65, 126, 130, 15)))
        self.finish()
        self.assertIn('did not back off', self.put.last_text)
        self.assertLess(np.abs(self.poses[-1][0] - IMAGING).max(), 14)

    def test_times_the_parts(self):
        self.make()
        self.put.start(self.spot(container(215, 65, 126, 130, 15)))
        self.finish()
        self.assertLessEqual({'first plan', 'over the rim', 'backing off'}, set(self.grip.mover.timing.stats))

    def test_lets_go_where_it_is_over_a_high_basket(self):
        now = (504, 460, 428, 175, 142)
        self.make(now)
        self.put.start(self.spot(container(195, 285, 250, 240, inside=100)))
        self.finish()
        self.assertEqual(self.put.last_text, PutInto.DONE, self.said)
        self.assertIsNone(self.grip.held)
        released = next(q for q, holding in self.poses if not holding)
        self.assertGreater(geo.tip_position(released, 30)[0], 215)

    def test_stop_keeps_the_object(self):
        self.make()
        moved = self.arm.send_servos

        def stop_soon(duration, targets):
            moved(duration, targets)
            if len(self.poses) == 15:
                self.grip.mover.stop_event.set()
        self.arm.send_servos = stop_soon
        self.put.start(self.spot(container(215, 65, 126, 130, 15)))
        self.finish()
        self.assertEqual(self.put.last_text, 'stopped')
        self.assertIsNotNone(self.grip.held)
        self.assertGreater(self.arm.pos[10], geo.GRIPPER_OPEN + 50)

    def test_refused_without_moving(self):
        self.make()
        self.put.start(self.spot(container(700, 300)))
        self.finish()
        self.assertIn('does not get over it', self.put.last_text)
        with self.assertRaises(Refused):
            self.put.start(self.spot(NoRim('nothing with a rim here')))
        self.grip.held = None
        with self.assertRaises(Refused):
            self.put.start(self.spot(container(210, 65, 126)))
        self.assertEqual(self.poses, [])

    def test_robot_moved_since_the_click(self):
        self.make()
        self.put.check(self.spot(container(300, 65, 126)))
        # 100 mm forward and 10 degrees to the left since then
        self.odometry.pose = OdomPose(100 + 100 * math.cos(0.3), 50 + 100 * math.sin(0.3), 0.3 + math.radians(10))
        rim = self.put.rim_now()
        np.testing.assert_allclose(rim.point, (200 * math.cos(math.radians(10)), -200 * math.sin(math.radians(10))), atol=1e-6)
        self.assertAlmostEqual(math.degrees(rim.direction), -10)


@unittest.skipIf(gw is None, 'ROS 2 is not sourced')
class DriveThere(Simulation):
    """The container stands in the odom frame, the simulated robot looks along x and drives exactly."""
    BOX = dict(height=110, opening=160, width=240)

    def make(self, pose=IMAGING, really_at=900.0, visible=True, lidar=((0.0, 2.0),), late=0.0):
        """late: mm the robot drives on while it gets the image of the second look."""
        super().make(pose)
        test, self.log, self.track = self, [], []

        class Odometry:                                          # K, pose, twist: as the ObjectFollower
            K, twist = K, None
            aim_at = lambda self, target, putting=True: test.log.append('aim')
            stop = lambda self: None
            depth_age = lambda self: 0.0
            pulses = property(lambda self: np.array([test.arm.pos[i] for i in range(1, 6)]))
            pose_time = property(lambda self: time.monotonic())

            def __init__(self):
                self.pose = OdomPose(0.0, 0.0, 0.0)

            def depth_source(self):
                front, half = really_at - self.pose.x, test.BOX['width'] / 2
                back, h, y = front + test.BOX['opening'], test.BOX['height'], -self.pose.y
                walls = [(front - 4, front, y - half, y + half, h), (back, back + 4, y - half, y + half, h),
                         (front, back, y - half - 4, y - half, h), (front, back, y + half, y + half + 4, h)]
                # the looker keeps the camera on it
                arm = geo.look_at((front, y, geo.FLOOR_Z + h - 40), K, IMAGING[:4])[0]
                for i in range(4):
                    test.arm.pos[i + 1] = float(arm[i])
                image = render_solids([*arm, IMAGING[4]], walls)
                self.pose = OdomPose(self.pose.x + late, self.pose.y, self.pose.yaw)
                return image if visible else np.zeros_like(image)
        self.odometry = Odometry()
        self.put.odometry = self.odometry

        class Node(FakeDriveNode):
            last = None

            def publish_velocity(self, x, y, w):
                now, pose = time.monotonic(), test.odometry.pose
                if self.last is not None and any(self.last[1]):
                    dt, (vx, vy, wz) = now - self.last[0], self.last[1]
                    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
                    test.odometry.pose = OdomPose(pose.x + 1000 * dt * (c * vx - s * vy), pose.y + 1000 * dt * (s * vx + c * vy),
                                                  pose.yaw + dt * wz)
                self.last = now, (x, y, w)
                test.track.append((now, test.odometry.pose.x, x, [test.arm.pos[i] for i in range(1, 6)]))
        points = types.SimpleNamespace(points=np.array(lidar), scan_time=time.monotonic() + 60)
        self.put.driver = SpotDriver(Node(), FakeDriveWidget(), self.odometry, points)
        self.put.driver.WATCHDOG = 2.0             # drawing the image takes long here, the robot has it already
        self.put.looker = types.SimpleNamespace(on_end=None, start=lambda inside_grip: self.log.append('look'),
                                                stop=self.log.append)

    def go(self, **kwargs):
        self.make(**kwargs)
        self.began = time.monotonic()
        self.put.start(self.spot(container(900, self.BOX['height'], self.BOX['opening'], self.BOX['width'], inside=15)))
        self.finish()

    def test_drives_on_until_the_image_is_there(self):
        self.go(really_at=930.0, late=70.0)
        self.assertEqual(self.put.last_text, 'put in', self.said)
        self.assertAlmostEqual(max(t[1] for t in self.track), 930 - 200, delta=30)

    def test_drives_looks_again_and_puts_it_in(self):
        self.go(really_at=930.0)                                 # the first measurement was 3 cm off
        self.assertEqual(self.put.last_text, 'put in', self.said)
        self.assertLess(time.monotonic() - self.began, 18.0)
        self.assertIsNone(self.grip.held)
        x = np.array([t[1] for t in self.track])
        self.assertAlmostEqual(x.max(), 930 - 200, delta=30)
        self.assertNotIn('first plan', self.grip.mover.timing.stats)     # from far away it never works
        released = next(q for q, holding in self.poses if not holding)
        inside = geo.tip_position(released, 30)[0] + x.max() - 930                    # tips behind the front rim
        self.assertAlmostEqual(x[-1], x.max() - max(100, inside + 50), delta=25)      # backed off
        # one drive: between start and arrival it does not stop
        speeds = np.array([t[2] for t in self.track[:int(x.argmax())]])
        moving = np.nonzero(speeds > 0.03)[0]
        self.assertLessEqual((speeds[moving[0]:moving[-1]] < 0.03).sum(), 3, speeds.round(2))
        # what reaches beyond the front rim is above it, all the time
        thing = _held_object(held_object(), 30, held_object().target[2] - geo.FLOOR_Z)
        for _, at, _, q in self.track[::3]:
            points = geo.outline(q) if at < x.max() - 50 and self.grip.held is None else \
                np.concatenate([geo.outline(q), (thing @ geo.gripper_pose(q).T)[:, :3]])
            beyond = points[points[:, 0] > 930 - at]
            if len(beyond):
                self.assertGreater(beyond[:, 2].min() - geo.FLOOR_Z, self.BOX['height'] + 10, at)
        released = next(q for q, holding in self.poses if not holding)
        self.assertAlmostEqual(geo.tip_position(released, 30)[0] + x.max(), 930 + 80, delta=20)

    def test_near_container_raises_the_arm_at_once(self):
        self.make(really_at=600.0)
        first = []
        raise_arm = self.put.raise_arm
        self.put.raise_arm = lambda: (first.append(self.odometry.pose.x), raise_arm())
        self.put.start(self.spot(container(600, self.BOX['height'], self.BOX['opening'], self.BOX['width'], inside=15)))
        self.finish()
        self.assertEqual(self.put.last_text, 'put in', self.said)
        self.assertEqual(len(first), 1)
        self.assertLess(first[0], 20)

    def ignores_commands(self, servo, times):
        """The servo stays where it is for so many tries to raise the arm, as servo 3 did on 2026-12-28."""
        send, travel, raises = self.arm.send_servos, self.grip.travel, []

        def stuck(duration, targets):
            before = self.arm.pos[servo]
            send(duration, targets)
            if len(raises) <= times:
                self.arm.pos[servo] = before
        self.grip.travel = lambda *args, **kwargs: (raises.append(1), travel(*args, **kwargs))
        self.arm.send_servos = stuck

    def test_does_not_drive_up_if_a_servo_does_not_move(self):
        self.make(really_at=600.0)
        self.ignores_commands(3, times=9)
        self.put.start(self.spot(container(600, self.BOX['height'], self.BOX['opening'], self.BOX['width'], inside=15)))
        self.finish()
        self.assertIn('the arm does not get up, servo 3 was sent to', self.put.last_text)
        self.assertLess(max(t[1] for t in self.track), 600 - 330 + 20)        # not nearer to it than WAITS
        self.assertIsNotNone(self.grip.held)

    def test_raises_the_arm_again_if_a_servo_did_not_move(self):
        self.make(really_at=600.0)
        self.ignores_commands(3, times=1)
        self.put.start(self.spot(container(600, self.BOX['height'], self.BOX['opening'], self.BOX['width'], inside=15)))
        self.finish()
        self.assertEqual(self.put.last_text, 'put in', self.said)

    def test_second_look_sees_nothing(self):
        self.go(visible=False)
        self.assertIn('The first measurement was used', self.put.last_text)
        self.assertIsNone(self.grip.held)

    def test_somewhere_else_now(self):
        self.go(really_at=1000.0)
        self.assertIn('Click on it again', self.put.last_text)
        self.assertIsNotNone(self.grip.held)

    def test_drive_fails(self):
        self.go(lidar=[(0.6, y) for y in np.arange(-3, 3, 0.03)] + [(-0.6, y) for y in np.arange(-3, 3, 0.03)])
        self.assertIn('Not put in, the drive ended', self.put.last_text)
        self.assertIsNotNone(self.grip.held)

    def test_stop_while_driving_up(self):
        self.make()
        self.put.start(self.spot(container(900, 110, 160, 240, inside=15)))
        while not self.put.raised.is_set():
            time.sleep(0.02)
        self.grip.halt()
        self.finish()
        self.assertEqual(self.put.last_text, 'stopped')
        self.assertIsNotNone(self.grip.held)


if __name__ == '__main__':
    unittest.main()
