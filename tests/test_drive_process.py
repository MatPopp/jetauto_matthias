"""drive/drive_process.py: when the wheels stop, and a drive in a real second process with a simulated robot. No ROS runs."""
import math
import pickle
import time
import types
import unittest

import numpy as np

from jetauto_panel.drive import drive_process as dp
from jetauto_panel.drive import spot_driver as sd
from jetauto_panel.drive.takeover import JOYSTICK

from helpers import FakeDriveNode, FakeDriveWidget

FAR = np.array([(-2.0, 0.0), (0.0, 2.0)])


def move(pose, speeds, dt):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return pose[0] + dt * (c * speeds[0] - s * speeds[1]), pose[1] + dt * (s * speeds[0] + c * speeds[1]), pose[2] + dt * speeds[2]


def robot(pipe):
    """In place of main(): the same loop with a perfect chassis."""
    sent = [(0.0, 0.0, 0.0)]
    wheels = dp.Wheels(lambda *v: sent.append(v), lambda *status: pipe.send(status))
    wheels.pose = (0.0, 0.0, 0.0)
    try:
        while True:
            while pipe.poll(dp.PERIOD if wheels.drive is None else 0.002):
                wheels.message(*pipe.recv(), time.monotonic())
            now = time.monotonic()
            wheels.pose, wheels.pose_at = move(wheels.pose, sent[-1], dp.PERIOD), now
            wheels.scan(FAR, now)
            wheels.cycle(now)
            time.sleep(dp.PERIOD)
    except (EOFError, OSError):
        pass


class Stops(unittest.TestCase):
    def setUp(self):
        self.sent, self.told = [], []
        self.wheels = dp.Wheels(lambda *v: self.sent.append(v), lambda *status: self.told.append(status))
        self.wheels.pose = (0.0, 0.0, 0.0)
        self.now = 100.0

    def go(self, seconds, panel=True, senses=True):
        for _ in range(round(seconds / 0.05)):
            self.now += 0.05
            if senses:
                self.wheels.pose_at = self.now
                self.wheels.scan(FAR, self.now)
            if panel:
                self.wheels.message('go on', 1, None, None, None, self.now)
            self.wheels.cycle(self.now)

    def begin(self):
        self.wheels.message('drive', 1, sd.ToPlace((1.0, 0.0, 0.0), np.zeros((0, 2)), 0.025, None, None), None, None, self.now)
        self.go(1.0)
        self.assertGreater(self.sent[-1][0], 0.1)

    def test_when_the_panel_is_silent_and_goes_on_when_it_is_back(self):
        self.begin()
        self.go(dp.QUIET + 0.1, panel=False)
        self.assertEqual(self.sent[-1], (0.0, 0.0, 0.0))
        self.go(0.5)
        self.assertGreater(self.sent[-1][0], 0.1)

    def test_ends_when_the_panel_stays_silent(self):
        self.begin()
        self.go(dp.GONE + 0.2, panel=False)
        self.assertIsNone(self.wheels.drive)
        self.assertEqual(self.sent[-3:], [(0.0, 0.0, 0.0)] * 3)

    def test_when_told_to(self):
        self.begin()
        self.wheels.message('stop', 1, None, None, None, self.now)
        self.assertEqual(self.sent[-3:], [(0.0, 0.0, 0.0)] * 3)
        before = len(self.sent)
        self.go(0.5)                                         # late messages of this drive change nothing
        self.assertEqual(len(self.sent), before)

    def test_without_odometry_or_lidar(self):
        self.begin()
        self.go(1.5, senses=False)
        self.assertEqual(self.sent[-1], (0.0, 0.0, 0.0))
        self.assertFalse(self.told[-1][3][0])

    def test_an_error_in_the_drive(self):
        self.begin()
        self.wheels.drive.step = None
        with self.assertRaises(TypeError):
            self.go(0.05)
        self.assertEqual(self.sent[-1], (0.0, 0.0, 0.0))
        self.assertIn('driving failed', self.told[-1][3][1])

    def test_the_arm_is_no_obstacle_a_moment_later_either(self):
        arm = np.array([[300.0, 0.0, 107.0]])
        self.wheels.message('drive', 1, sd.ToPlace((1.0, 0.0, 0.0), np.zeros((0, 2)), 0.025, None, None), None, arm, 100.0)
        self.wheels.message('go on', 1, None, None, arm + [0, 0, 200], 100.3)
        self.wheels.scan(np.array([(0.3, 0.0), (0.6, 0.0)]), 100.4)
        self.assertEqual(self.wheels.points.tolist(), [[0.6, 0.0]])


class Beside(unittest.TestCase):
    def setUp(self):
        self.process = dp.DriveProcess(robot).warm_up()
        self.addCleanup(self.process.close)
        self.widget = FakeDriveWidget()
        odometry = types.SimpleNamespace(pose=types.SimpleNamespace(x=0.0, y=0.0, yaw=0.0), pose_time=0.0)
        self.driver = sd.SpotDriver(FakeDriveNode(), self.widget, odometry, types.SimpleNamespace(points=None, scan_time=0.0))
        self.driver.process = self.process
        self.assertTrue(self.process.pipe.poll(0) or True)

    def test_drives_past_via_and_arrives(self):
        passed, said = [], []
        end = self.driver.drive_to((-0.3, 0.2, 0.5), np.zeros((0, 2)), say=said.append, via=(-0.1, 0.0, 0.0), passing=lambda: passed.append(1))
        self.assertEqual(end, (True, 'Arrived'))
        self.assertEqual(passed, [1])
        self.assertIn('to go', said[0])
        self.assertFalse(self.widget.paused)

    def test_what_the_panel_says_meanwhile_arrives(self):
        hold = [True]
        begin = time.monotonic()

        def goal():
            hold[0] = time.monotonic() - begin < 5.0
            return (0.3, 0.0), 0.0, 0.8, hold[0]
        self.assertEqual(self.driver.drive_up((0.15, 0.0), goal, lambda: None), (True, 'Arrived'))
        self.assertGreater(time.monotonic() - begin, 5.0)

    def test_the_camera_corrects_the_place_on_the_way(self):
        offs = None, (0.05, -0.04)
        drive = sd.ToPlace((0.6, 0.0, 0.0), np.zeros((0, 2)), 0.02, None, np.array([[0.8, 0.0]]))
        pose = np.zeros(3)
        for i in range(400):
            command = drive.step(0.05 * i, 0.05, pose, np.array([[2.0, 2.0]]), 0.0, offs[i > 20])
            if command.done:
                break
            pose += 0.05 * np.array([command.vx, command.vy, command.wz])
        self.assertTrue(command.ok, command.text)
        self.assertLess(math.dist(pose[:2], (0.65, -0.04)), 0.03)
        np.testing.assert_allclose(drive.thing, [[0.85, -0.04]])

    def test_stop_and_joystick(self):
        began = time.monotonic()
        far = (2.0, 0.0, 0.0), np.zeros((0, 2))
        self.assertEqual(self.driver.drive_to(*far, cancelled=lambda: time.monotonic() - began > 1.5), (False, 'stopped'))

        def touch():
            if self.widget.interrupt is not None and time.monotonic() - began > 3.0:
                self.widget.interrupt()
            return False
        self.assertEqual(self.driver.drive_to(*far, cancelled=touch), (False, JOYSTICK))

    def test_the_process_dies(self):
        began, killed = time.monotonic(), []

        def cancelled():
            if time.monotonic() - began > 2.0 and not killed:
                killed.append(self.process.process.kill())
            return False
        ok, reason = self.driver.drive_to((2.0, 0.0, 0.0), np.zeros((0, 2)), cancelled=cancelled)
        self.assertEqual((ok, reason), (False, 'the drive process has ended'))
        self.assertEqual(self.driver.drive_node.sent[-1][1:], (0.0, 0.0, 0.0))
        self.assertEqual(self.driver.straight(0.1, quick=True), (True, 'Arrived'))              # a new one is started

    def test_everything_that_is_driven_can_be_sent(self):
        for drive in (sd.ToSpot((1, 0), True), sd.Straight(0.1, True), sd.UpTo((1, 0), 0.0, (), (), True)):
            pickle.loads(pickle.dumps(drive))


class TooTight(unittest.TestCase):
    def test_takes_the_wide_way_or_gives_up_soon(self):
        from jetauto_panel.drive import navigate
        nav = navigate.Navigator(sd.FREE, face=0.0, looks=True)
        walls = np.array([(0.35, y) for y in np.arange(-1.5, 1.5, 0.04)])                # no way at all
        now, command = 0.0, None
        while command is None or not command.done:
            now += 0.05
            command = nav.step(0.05, (0.0, 0.0, 0.0), (0.8, 0.0), walls, 0.0, now)
            self.assertLess(now, 1.5)
        self.assertFalse(command.ok)


if __name__ == '__main__':
    unittest.main()
