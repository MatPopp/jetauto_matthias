"""Move Here: the speeds (simulated robot, simulated lidar) and the driver (fake robot, fake lidar, real threads).
Nothing real moves."""
import math
import threading
import time
import types
import unittest

import numpy as np

from jetauto_panel.drive import approach as ap
from jetauto_panel.tracking import object_tracker as ot

from helpers import FakeDriveNode, FakeDriveWidget


def to_base(point, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    dx, dy = point[0] - pose[0], point[1] - pose[1]
    return (c * dx + s * dy, -s * dx + c * dy)


def drive(target, pose=(0.0, 0.0, 0.0), obstacles=None, seen=lambda t: True, seconds=40, dt=0.05, limits=None,
          lidar_age=0.0):
    """World: target (x, y) m, lidar points `obstacles` (n, 2) in the world. Returns the history and the last command."""
    approach = ap.Approach(limits)
    pose = list(pose)
    history, t, lost = [], 0.0, 0.0
    command = ap.Command()
    while t < seconds:
        base = to_base(target, pose)
        points = None
        if obstacles is not None:
            points = np.array([to_base(p, pose) for p in obstacles]).reshape(-1, 2)
        else:
            points = np.zeros((0, 2))
        is_seen = seen(t)
        lost = 0.0 if is_seen else lost + dt
        command = approach.step(dt, base, is_seen, lost, points, lidar_age)
        history.append((t, tuple(pose), command, base))
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose[0] += (command.vx * c - command.vy * s) * dt
        pose[1] += (command.vx * s + command.vy * c) * dt
        pose[2] += command.wz * dt
        t += dt
        if command.done:
            break
    return history, command


class Chassis:
    """The real chassis as measured (2026-12-21, commands against the gyro): it follows 0.1 s late with a lag of 0.1 s,
    and every wheel ignores speeds below 4 cm/s. The odometry reports the place `odometry` seconds late."""
    ARM = (0.17706 + 0.17165) / 2

    def __init__(self, delay=0.10, lag=0.10, dead=0.04, odometry=0.12, step=0.01):
        self.lag, self.dead, self.h = lag, dead, step
        self.pose, self.wheels = [0.0, 0.0, 0.0], np.zeros(4)
        self.commands = [(0.0, 0.0, 0.0)] * int(round(delay / step))
        self.poses = [(0.0, 0.0, 0.0)] * int(round(odometry / step))
        self.reported = (0.0, 0.0, 0.0)
        self.wz = 0.0

    def move(self, command, seconds):
        k = self.ARM
        for _ in range(int(round(seconds / self.h))):
            self.commands.append(command)
            x, y, w = self.commands.pop(0)
            wanted = np.array([x - y - w * k, x + y - w * k, x + y + w * k, x - y + w * k])
            wanted[np.abs(wanted) < self.dead] = 0.0
            self.wheels += (wanted - self.wheels) * self.h / self.lag
            a, b, c, d = self.wheels
            vx, vy, self.wz = (a + b + c + d) / 4, (-a + b + c - d) / 4, (-a - b + c + d) / 4 / k
            co, si = math.cos(self.pose[2]), math.sin(self.pose[2])
            self.pose[0] += (vx * co - vy * si) * self.h
            self.pose[1] += (vx * si + vy * co) * self.h
            self.pose[2] += self.wz * self.h
            self.poses.append(tuple(self.pose))
            self.reported = self.poses.pop(0)


def drive_real(target, **chassis):
    """Like drive(), with the measured chassis. Returns (seconds, last command, final place of the target, turn rates)."""
    approach, robot, t, rates = ap.Approach(), Chassis(**chassis), 0.0, []
    command = ap.Command()
    while t < 30 and not command.done:
        command = approach.step(0.05, to_base(target, robot.reported), True, 0.0, np.zeros((0, 2)), 0.0)
        robot.move((command.vx, command.vy, command.wz), 0.05)
        rates.append(robot.wz)
        t += 0.05
    robot.move((0.0, 0.0, 0.0), 0.5)
    return t, command, to_base(target, robot.pose), np.array(rates)


def wall(x0, x1, y0, y1, step=0.03):
    xs, ys = np.arange(x0, x1 + 1e-9, step), np.arange(y0, y1 + 1e-9, step)
    return np.array([(x, y) for x in xs for y in ys])


class Speeds(unittest.TestCase):
    def check_smooth(self, history):
        L = ap.Limits()
        v = np.array([[c.vx, c.vy, c.wz] for _, _, c, _ in history])
        dt = 0.05
        a = np.diff(v, axis=0) / dt
        j = np.diff(a, axis=0) / dt
        speed = np.hypot(v[:, 0], v[:, 1])
        self.assertLessEqual(speed.max(), L.v_max * 1.02)
        self.assertLessEqual(np.hypot(a[:, 0], a[:, 1]).max(), L.a_max * 1.5 + 1e-6)
        self.assertLessEqual(np.abs(a[:, 2]).max(), L.aw_max * 1.05)
        self.assertLessEqual(np.abs(j[:, :2]).max(), L.jerk * 1.05 * 1.5)
        self.assertLessEqual(np.abs(j[:, 2]).max(), L.jerk_w * 1.05)
        self.assertLess(abs(v[0]).max(), L.v_min + 0.005)            # starts from (almost) rest: at most the minimum speed

    def arrived(self, history, command, target):
        self.assertTrue(command.ok, command.text)
        _, pose, _, _ = history[-1]
        x, y = to_base(target, pose)
        self.assertLess(abs(math.hypot(x, y) - math.hypot(*ap.GOAL)), ap.Limits().tolerance + 0.005)
        self.assertLess(abs(math.atan2(y, x) - math.atan2(*ap.GOAL[::-1])), ap.Limits().tolerance_angle + 0.01)

    def test_goal_is_1_cm_nearer_than_where_the_camera_looks(self):
        self.assertAlmostEqual(math.hypot(*ap.IMAGING_SPOT) - math.hypot(*ap.GOAL), ap.SHORTFALL, places=4)
        self.assertAlmostEqual(ap.SHORTFALL, 0.01)

    def test_straight_ahead(self):
        history, command = drive((0.9, 0.0))
        self.arrived(history, command, (0.9, 0.0))
        self.check_smooth(history)
        self.assertLess(history[-1][0], 15)

    def test_ahead_and_to_the_side_turns_and_translates_at_once(self):
        history, command = drive((0.7, 0.4))
        self.arrived(history, command, (0.7, 0.4))
        self.check_smooth(history)
        both = [c for _, _, c, _ in history if abs(c.wz) > 0.05 and math.hypot(c.vx, c.vy) > 0.03]
        self.assertGreater(len(both), 5)

    def test_translation_and_turn_start_together_and_the_turn_ends_at_half_the_distance(self):
        for target in ((0.7, 0.4), (1.2, -0.5), (0.9, 0.0), (0.6, 0.45)):
            history, command = drive(target)
            self.arrived(history, command, target)
            first = next(i for i, (_, _, c, _) in enumerate(history) if c.wz != 0 or c.vx != 0)
            start = history[first + 10]                                  # half a second later
            b0 = math.atan2(history[0][3][1], history[0][3][0]) - math.atan2(ap.GOAL[1], ap.GOAL[0])
            if abs(b0) > math.radians(10):
                self.assertGreater(math.hypot(start[2].vx, start[2].vy), 0.04, target)     # it drives already
                self.assertGreater(abs(start[2].wz), 0.05, target)                         # and turns already
            d0 = math.hypot(*history[0][3]) - math.hypot(*ap.GOAL)
            # when half of the distance is done (30 % of the rest of the way is still left), the turn is nearly done
            late = next(h for h in history if math.hypot(*h[3]) - math.hypot(*ap.GOAL) <= 0.5 * d0)
            turn_left = abs(math.atan2(late[3][1], late[3][0]) - math.atan2(ap.GOAL[1], ap.GOAL[0]))
            self.assertLess(turn_left, max(math.radians(4), 0.15 * abs(b0)), (target, math.degrees(turn_left)))

    def test_far_to_the_side_and_even_behind(self):
        for target in ((0.1, 0.7), (0.3, -0.8), (-0.5, 0.4)):
            history, command = drive(target, seconds=60)
            self.arrived(history, command, target)

    TARGETS = ((0.129, -0.737), (-0.177, -0.819), (0.6, 0.5), (0.8, 0.0), (0.5, -0.5), (0.25, 0.12), (0.24, -0.1))

    def test_the_real_chassis_does_not_swing(self):
        for target in self.TARGETS:             # the first two are the recorded drives, 9.0 s and 6.8 s long before
            seconds, command, (x, y), rates = drive_real(target)
            self.assertTrue(command.ok, (target, command.text))
            turning = np.sign(rates[np.abs(rates) > 0.05])
            self.assertEqual(np.count_nonzero(np.diff(turning)), 0, target)       # never turns back
            self.assertLess(abs(math.hypot(x, y) - math.hypot(*ap.GOAL)), 0.02, target)
            self.assertLess(abs(math.atan2(y, x)), math.radians(9), target)
            self.assertLess(seconds, 6.0, target)

    def test_arrives_with_a_chassis_that_is_slower_or_faster_than_measured(self):
        for chassis in (dict(delay=0.18, lag=0.15), dict(delay=0.01, lag=0.01, dead=0.0), dict(dead=0.049)):
            for target in self.TARGETS:
                seconds, command, (x, y), _ = drive_real(target, **chassis)
                self.assertTrue(command.ok, (chassis, target, command.text))
                self.assertLess(abs(math.hypot(x, y) - math.hypot(*ap.GOAL)), 0.03, (chassis, target))
                self.assertLess(seconds, 7.0, (chassis, target))

    def test_never_backs_up(self):
        history, command = drive((0.9, 0.2))
        self.assertGreater(min(c.vx for _, _, c, _ in history), -0.01)

    def test_already_nearer_ends_without_moving(self):
        history, command = drive((0.10, 0.0))
        self.assertTrue(command.done)
        self.assertFalse(command.ok)
        self.assertIn('nearer', command.text)
        self.assertEqual((command.vx, command.vy, command.wz), (0, 0, 0))

    def test_too_far(self):
        _, command = drive((5.0, 0.0))
        self.assertFalse(command.ok)
        self.assertIn('away', command.text)

    def test_a_wall_in_the_way_stops_it_in_front(self):
        target = (1.2, 0.0)
        history, command = drive(target, obstacles=wall(0.6, 0.62, -0.8, 0.8), seconds=30)
        self.assertTrue(command.done)
        self.assertFalse(command.ok)
        self.assertIn('in the way', command.text)
        front = max(p[0] for _, p, _, _ in history) + ap.FOOTPRINT['front']
        self.assertLess(front, 0.6 - ap.Limits().margin)           # the margin stays free
        self.assertGreater(front, 0.35)                            # but it did drive towards it
        self.check_smooth(history)

    def test_something_beside_the_path_is_no_obstacle(self):
        target = (0.9, 0.0)
        history, command = drive(target, obstacles=wall(0.2, 0.9, 0.35, 0.37))
        self.arrived(history, command, target)

    def test_the_object_itself_is_no_obstacle(self):
        target = (0.9, 0.0)
        ring = np.array([(target[0] + 0.07 * math.cos(a), target[1] + 0.07 * math.sin(a))
                         for a in np.linspace(math.pi / 2, 3 * math.pi / 2, 12)])
        history, command = drive(target, obstacles=ring)
        self.arrived(history, command, target)

    def test_an_obstacle_that_is_removed_lets_it_go_on(self):
        approach = ap.Approach()
        blocked = wall(0.17, 0.19, -0.5, 0.5)
        for _ in range(10):
            command = approach.step(0.05, (1.0, 0.0), True, 0.0, blocked, 0.0)
        self.assertIn('Blocked', command.text)
        self.assertEqual((command.vx, command.vy), (0, 0))
        command = approach.step(0.05, (1.0, 0.0), True, 0.0, np.zeros((0, 2)), 0.0)
        self.assertFalse(command.done)
        for _ in range(20):
            command = approach.step(0.05, (1.0, 0.0), True, 0.0, np.zeros((0, 2)), 0.0)
        self.assertGreater(command.vx, 0.02)

    def test_slow_when_the_object_is_not_seen_and_it_gives_up(self):
        history, command = drive((1.0, 0.0), seen=lambda t: t < 1.0 or t > 20)
        fastest = max(math.hypot(c.vx, c.vy) for t, _, c, _ in history if 2.0 < t < 3.0)
        self.assertLess(fastest, 0.5 * ap.Limits().v_max + 0.02)
        history, command = drive((1.0, 0.0), seen=lambda t: t < 1.0)
        self.assertTrue(command.done and not command.ok)
        self.assertIn('not seen', command.text)

    def test_lost_near_the_end_it_arrives_by_odometry(self):
        history, command = drive((0.58, 0.0), seen=lambda t: t < 2.0)
        self.assertTrue(command.ok, command.text)
        history, command = drive((0.58, 0.0), seen=lambda t: t < 2.0, obstacles=wall(0.30, 0.32, -0.5, 0.5))
        self.assertFalse(command.ok)
        # not if it never gets there
        approach = ap.Approach()
        approach.step(0.05, (0.4, 0.0), False, 0.1, np.zeros((0, 2)), 0.0)
        self.assertFalse(approach.step(0.05, (0.4, 0.0), False, 9.0, np.zeros((0, 2)), 0.0).done)
        self.assertTrue(approach.step(0.05, (0.4, 0.0), False, 10.1, np.zeros((0, 2)), 0.0).done)

    def test_no_lidar_no_driving(self):
        history, command = drive((0.9, 0.0), lidar_age=2.0)
        self.assertTrue(command.done and not command.ok)
        self.assertIn('lidar', command.text)
        approach = ap.Approach()
        self.assertIn('lidar', approach.step(0.05, (0.9, 0), True, 0, None, 0.0).text)

    def test_unknown_position(self):
        self.assertIn('not known', ap.Approach().step(0.05, None, True, 0, np.zeros((0, 2)), 0.0).text)

    def test_the_lidar_looks_backwards(self):
        # one point 0.5 m ahead of base_link: seen by the lidar (4.8 cm ahead of base_link) at the angle 180 degrees
        angles = np.array([math.pi, math.pi / 2 + 0.1])
        points = ap.lidar_points([0.5 - ap.LIDAR_POSITION, 1.0], angles[0], 0.0)
        self.assertAlmostEqual(points[0][0], 0.5, places=3)
        self.assertAlmostEqual(points[0][1], 0.0, places=3)
        # angle 90 degrees of the lidar is to the right of the robot
        right = ap.lidar_points([1.0], math.pi / 2, 0.0)
        self.assertAlmostEqual(right[0][1], -1.0, places=3)
        self.assertEqual(len(ap.lidar_points([float('inf'), 0.01, 20.0], 0, 0.1)), 0)


# --------------------------------------------------------------------------------------------------- the driver

try:
    from jetauto_panel.drive import approach_driver
except ImportError:
    approach_driver = None


class FakeNode:
    def __init__(self):
        self.scan = None
        self.errors = []

    def create_subscription(self, kind, topic, callback, qos, callback_group=None):
        if topic == '/scan':
            self.scan = callback

    def get_logger(self):
        return types.SimpleNamespace(error=lambda text, **k: self.errors.append(text))


class FakeLooker:
    def __init__(self):
        self.running, self.beyond, self.on_end, self.stops = False, 0.0, lambda r: None, []
        self.fail = None
        self.settled = True

    def start(self):
        if self.fail:
            raise RuntimeError(self.fail)
        self.running = True

    def stop(self, reason='stopped', wait=True):
        self.stops.append(reason)
        self.running = False


class FakeFollower:
    """The robot is simulated: it moves with the speeds that were published (perfect odometry)."""
    def __init__(self, target_xy):
        self.pose = ot.OdomPose(0.0, 0.0, 0.0)
        self.target = ot.Target((target_xy[0] * 1000, target_xy[1] * 1000, -25.0), self.pose)
        self.last = types.SimpleNamespace(state='seen')
        self.lost_for = 0.0
        self.image_time = self.pose_time = time.monotonic()
        self.fresh = True
        self.pulses = np.array([521.0, 361, 310, 72, 515])          # the imaging position


@unittest.skipIf(approach_driver is None, 'ROS 2 is not sourced')
class Driver(unittest.TestCase):
    def setUp(self):
        self.node, self.drive_node, self.widget, self.looker = FakeNode(), FakeDriveNode(), FakeDriveWidget(), FakeLooker()
        self.follower = FakeFollower((0.55, 0.1))
        self.driver = approach_driver.ApproachDriver(self.node, self.drive_node, self.widget, self.follower, self.looker)
        self.ended = []
        self.driver.on_end = lambda reason, ok: self.ended.append((reason, ok))
        self.texts = []
        self.driver.on_text = self.texts.append
        self.lidar(True)
        self.world = threading.Thread(target=self.simulate, daemon=True)
        self.alive = True
        self.world.start()

    def tearDown(self):
        self.driver.stop()
        self.alive = False
        self.world.join(1.0)

    def lidar(self, on=True):
        self.lidar_on = on

    def simulate(self):
        """The robot moves with the last speed; camera, odometry and lidar report at 20 Hz."""
        last = time.monotonic()
        while self.alive:
            time.sleep(0.05)
            now = time.monotonic()
            dt, last = now - last, now
            if self.drive_node.sent:
                _, vx, vy, wz = self.drive_node.sent[-1]
                p = self.follower.pose
                c, s = math.cos(p.yaw), math.sin(p.yaw)
                self.follower.pose = ot.OdomPose(p.x + (vx * c - vy * s) * dt * 1000, p.y + (vx * s + vy * c) * dt * 1000,
                                                 p.yaw + wz * dt)
            if self.follower.fresh:
                self.follower.image_time = self.follower.pose_time = now
            if self.lidar_on:
                self.node.scan(types.SimpleNamespace(ranges=[10.0] * 5, angle_min=math.pi - 0.04, angle_increment=0.02,
                                                     range_min=0.1))
                self.node.scan_age = now

    def wait_end(self, seconds=20):
        end = time.monotonic() + seconds
        while time.monotonic() < end and (self.driver.running or not self.ended):
            time.sleep(0.05)
        time.sleep(0.1)

    def wait_driving(self):
        end = time.monotonic() + 3
        while time.monotonic() < end and not any(abs(v[1]) > 0.02 or abs(v[3]) > 0.02 for v in self.drive_node.sent):
            time.sleep(0.02)

    def start(self):
        time.sleep(0.2)
        self.driver.start()

    def test_drives_there_and_gives_everything_back(self):
        self.start()
        self.assertTrue(self.widget.paused)
        self.assertAlmostEqual(self.looker.beyond, 10.0)
        self.wait_end()
        self.assertEqual(self.ended and self.ended[0][1], True, self.ended)
        x, y, _ = self.follower.target.in_base(self.follower.pose)
        self.assertLess(math.hypot(x / 1000 - ap.GOAL[0], y / 1000 - ap.GOAL[1]), 0.03)
        self.assertEqual(self.drive_node.sent[-1][1:], (0.0, 0.0, 0.0))
        self.assertFalse(self.widget.paused)
        self.assertIsNone(self.widget.interrupt)
        self.assertEqual(self.looker.beyond, 0.0)
        self.assertFalse(self.looker.running)

    def test_ends_as_soon_as_the_arm_looks_at_the_object(self):
        for settled, least, most in ((True, 0.0, 0.3), (False, 1.4, 1.8)):
            self.looker.settled = settled
            begin = time.monotonic()
            self.driver.hold_until_arm_is_settled()
            self.assertTrue(least <= time.monotonic() - begin <= most, settled)

    def test_stop_stops_within_a_fraction_of_a_second(self):
        self.start()
        self.wait_driving()
        t = time.monotonic()
        self.driver.stop('STOP')
        self.assertFalse(self.driver.running)
        self.assertLess(time.monotonic() - t, 0.5)
        self.assertEqual(self.drive_node.sent[-1][1:], (0.0, 0.0, 0.0))
        self.assertEqual(self.ended[0][0], 'STOP')
        self.assertFalse(self.widget.paused)

    def test_a_joystick_touch_stops_it(self):
        self.start()
        self.wait_driving()
        self.widget.interrupt()
        self.wait_end(2)
        self.assertIn('joystick', self.ended[0][0])
        self.assertEqual(self.drive_node.sent[-1][1:], (0.0, 0.0, 0.0))

    def test_stale_camera_stops_it(self):
        self.start()
        self.wait_driving()
        self.follower.fresh = False
        self.wait_end(3)
        self.assertIn('camera', self.ended[0][0])
        self.assertEqual(self.drive_node.sent[-1][1:], (0.0, 0.0, 0.0))

    def test_the_arm_stopping_stops_the_robot(self):
        self.start()
        self.wait_driving()
        self.looker.running = False
        self.wait_end(3)
        self.assertIn('arm', self.ended[0][0])

    def test_a_stalled_loop_is_stopped_by_the_watchdog(self):
        self.start()
        self.wait_driving()
        real = self.driver.check_inputs
        stalled = threading.Event()

        def slow(now):
            if not stalled.is_set():
                stalled.set()
                time.sleep(0.7)
            return real(now)
        self.driver.check_inputs = slow
        t = time.monotonic()
        stalled.wait(2)
        time.sleep(0.5)
        zeros = [s for s in self.drive_node.sent if s[0] > t and s[1:] == (0.0, 0.0, 0.0)]
        self.assertTrue(zeros)                                       # zero speeds came while the loop hung
        self.wait_end(3)
        self.assertFalse(self.driver.running)

    def test_does_not_start_without_lidar_or_place_or_arm(self):
        self.lidar_on = False
        time.sleep(1.0)
        with self.assertRaises(RuntimeError) as e:
            self.driver.start()
        self.assertIn('lidar', str(e.exception))
        self.assertFalse(self.widget.paused)
        self.lidar(True)
        time.sleep(0.2)
        self.looker.fail = 'the arm is busy'
        with self.assertRaises(RuntimeError):
            self.driver.start()
        self.assertFalse(self.widget.paused)
        self.assertEqual(self.looker.beyond, 0.0)
        self.looker.fail = None
        self.follower.target = None
        with self.assertRaises(RuntimeError):
            self.driver.start()
        self.assertEqual(self.drive_node.sent, [])


if __name__ == '__main__':
    unittest.main()
