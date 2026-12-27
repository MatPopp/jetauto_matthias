""""Move to pose" (navigation/nav_driver.py) and the programs it needs (nav_services.py). No ROS and nothing moves."""
import signal
import subprocess
import threading
import time
import types
import unittest

import numpy as np

from jetauto_panel.navigation.map_files import Refused
from jetauto_panel.navigation.nav_services import NavServices

from helpers import IMAGING, FakeDriveNode, FakeDriveWidget

try:
    from jetauto_panel.navigation import nav_driver
except ImportError:  # ROS 2 not sourced
    nav_driver = None

TRAVEL = (500, 750, 0, 375, 500)
SCAN = types.SimpleNamespace(ranges=[float('inf')], angle_min=0.0, angle_increment=0.1, range_min=0.1)
POSE = types.SimpleNamespace(name='Pose 1', x=1.0, y=0.0, yaw=0.0)


class FakeNav:
    def __init__(self):
        self.goals, self.beats, self.cancelled, self.result = [], [], 0, None
        self.route, self.left, self.up = [], None, True
        self.driven = []

    def ready(self):
        return self.up

    def send(self, pose):
        self.goals.append(pose)
        self.result = None

    def status(self):
        return self.result

    def cancel(self):
        self.cancelled += 1
        self.route = []

    def drive(self, *speeds):
        self.driven.append(speeds)

    def beat(self, data):
        self.beats.append(data)


class FakeGrip:
    """The arm: travel() takes until `there` is set."""

    def __init__(self):
        self.busy, self.there, self.held, self.hovering = threading.Lock(), threading.Event(), None, None
        self.travelled = []
        self.config = {'imaging_pose': IMAGING}
        self.mover = types.SimpleNamespace(arm=np.array(IMAGING, float), gripper=325.0, start=lambda: None,
                                           stop_event=threading.Event())

    def floor_z(self):
        return -150.0

    def travel(self, goal, opening, exact=True):
        self.travelled.append(goal)
        while not self.there.wait(0.01):
            if self.mover.stop_event.is_set():
                raise RuntimeError('stopped')

    def run(self, name, action):
        if not self.busy.acquire(blocking=False):
            return False

        def work():
            self.mover.stop_event.clear()
            try:
                action()
            except RuntimeError:
                pass
            finally:
                self.busy.release()
        threading.Thread(target=work, daemon=True).start()
        return True


def until(condition, seconds=2.0):
    end = time.monotonic() + seconds
    while not condition() and time.monotonic() < end:
        time.sleep(0.01)
    return condition()


@unittest.skipIf(nav_driver is None, 'ROS 2 is not sourced')
class Driving(unittest.TestCase):
    def setUp(self):
        self.drive_node, self.drive_widget, self.nav, self.grip = FakeDriveNode(), FakeDriveWidget(), FakeNav(), FakeGrip()
        self.mapping = types.SimpleNamespace(state=nav_driver.RUNNING, mode='2D')
        self.scan, self.problem, self.frame, self.gripping = True, '', 'map', False
        self.place = None                      # of the robot in the map, a 4 x 4 matrix
        self.driver = nav_driver.NavDriver(
            self.drive_node, self.drive_widget, self.nav, types.SimpleNamespace(problem=lambda: self.problem),
            self.mapping, types.SimpleNamespace(has_scan=lambda: self.scan, robot=lambda frame: self.place, scan=SCAN),
            self.grip,
            types.SimpleNamespace(pulses=np.array(IMAGING, float)), TRAVEL, lambda: self.frame,
            busy=[(lambda: self.gripping, 'A grip action runs')])

    def tearDown(self):
        self.driver.close()
        self.grip.there.set()

    def top_speed(self):
        return self.nav.beats[-1][0]

    def test_refusals_move_nothing(self):
        for name, value in (('state', 'idle'), ('frame', 'odom'), ('scan', False), ('problem', 'x has ended'),
                            ('gripping', True)):
            self.setUp()
            setattr(self.mapping if name == 'state' else self, name, value)
            with self.assertRaises(Refused, msg=name):
                self.driver.move(POSE)
            self.assertEqual((self.nav.goals, self.grip.travelled, self.drive_widget.paused), ([], [], False), name)
            self.driver.close()

    def test_goal_and_arm_start_together_and_the_speed_is_low_until_the_arm_is_there(self):
        self.driver.move(POSE)
        self.assertEqual(self.nav.goals, [POSE])
        self.assertTrue(until(lambda: self.grip.travelled))
        self.assertTrue(self.drive_widget.paused)
        self.assertEqual(self.top_speed(), nav_driver.SLOW)
        self.grip.there.set()
        self.assertTrue(until(lambda: self.top_speed() == nav_driver.FAST))
        self.assertTrue(self.grip.busy.locked(), 'the arm is kept during the drive')

    def check_ended(self, text):
        self.assertTrue(until(lambda: not self.driver.running))
        with self.driver.lock:                  # until everything is done
            pass
        self.assertIn(text, self.driver.text)
        self.assertEqual(self.top_speed(), 0.0)
        self.assertEqual(self.nav.cancelled, 1)
        self.assertEqual(self.drive_node.sent[-1][1:], (0.0, 0.0, 0.0))
        self.assertFalse(self.drive_widget.paused)
        self.assertTrue(until(lambda: not self.grip.busy.locked()), 'the arm is given back')

    def end(self, how, text):
        self.driver.move(POSE)
        self.grip.there.set()
        self.assertTrue(until(lambda: self.top_speed() == nav_driver.FAST))
        how()
        self.check_ended(text)

    def test_arrived(self):
        self.end(lambda: setattr(self.nav, 'result', nav_driver.ARRIVED), 'Arrived at Pose 1')

    def test_stop(self):
        self.end(lambda: self.driver.stop('STOP'), 'STOP')

    def test_joystick(self):
        self.end(lambda: self.drive_widget.interrupt(), 'joystick')

    def test_mapping_ends(self):
        self.end(lambda: setattr(self.mapping, 'state', 'stopping'), 'mapping')

    def test_a_program_ends(self):
        self.end(lambda: setattr(self, 'problem', 'relay has ended'), 'relay has ended')

    def test_no_lidar(self):
        self.end(lambda: setattr(self, 'scan', False), 'lidar')

    def test_nav2_gives_up(self):
        self.end(lambda: setattr(self.nav, 'result', 'Nav2 found no way there'), 'no way')

    def test_waiting_stop_leaves_the_arm_free(self):
        self.driver.move(POSE)
        self.assertTrue(until(lambda: self.grip.travelled))
        self.driver.stop('keyboard control', wait=True)
        self.assertTrue(self.grip.busy.acquire(blocking=False))

    def test_stop_ends_the_arm_movement(self):
        self.driver.move(POSE)
        self.assertTrue(until(lambda: self.grip.travelled))
        self.driver.stop('STOP')
        self.assertTrue(self.grip.mover.stop_event.is_set())
        self.check_ended('STOP')

    def test_arriving_lets_the_arm_finish(self):
        self.driver.move(POSE)
        self.assertTrue(until(lambda: self.grip.travelled))
        self.nav.result = nav_driver.ARRIVED
        self.assertTrue(until(lambda: not self.driver.running))
        self.assertFalse(self.grip.mover.stop_event.is_set())
        self.assertTrue(self.grip.busy.locked())
        self.grip.there.set()
        self.assertTrue(until(lambda: not self.grip.busy.locked()))

    def test_in_3d_mapping_the_arm_is_left_alone(self):
        self.mapping.mode = '3D'
        self.grip.busy.acquire()
        self.driver.move(POSE)
        self.assertEqual((self.nav.goals, self.grip.travelled, self.top_speed()), ([POSE], [], nav_driver.FAST))

    def test_close_to_the_pose_it_drives_the_final_step_itself(self):
        self.place = np.eye(4)
        self.place[0, 3] = 0.8                  # 20 cm before the pose
        self.driver.move(POSE)
        self.grip.there.set()
        self.nav.route = [(0.8, 0.0), (1.0, 0.0)]
        self.assertTrue(until(lambda: self.nav.driven))
        self.assertEqual(self.nav.cancelled, 1)
        self.assertGreater(self.nav.driven[0][0], 0.04)
        self.place = np.eye(4)
        self.place[0, 3] = 0.99
        self.assertTrue(until(lambda: not self.driver.running, 4.0))
        self.assertIn('Arrived', self.driver.text)

    def test_it_takes_over_if_nav2_dithers_near_the_pose(self):
        self.driver.DITHERING = 0.3
        self.place = np.eye(4)
        self.place[0, 3] = 0.5                  # 50 cm before the pose, and it stays there
        self.driver.move(POSE)
        self.assertTrue(until(lambda: self.nav.driven))

    def test_another_pose_while_driving(self):
        self.driver.move(POSE)
        self.driver.move(POSE)
        self.assertEqual(len(self.nav.goals), 2)
        self.assertTrue(until(lambda: self.grip.travelled))
        self.assertEqual(len(self.grip.travelled), 1)


class Services(unittest.TestCase):
    def test_start_watch_and_stop(self):
        processes, signals = [], []

        def popen(command, **options):
            process = types.SimpleNamespace(pid=len(processes), code=None, command=command)
            process.poll = lambda: process.code
            process.wait = lambda timeout: None
            processes.append(process)
            return process
        services = NavServices(popen=popen, killpg=lambda pid, sig: signals.append((pid, sig)))
        self.assertIn('not running', services.problem())
        services.start()
        services.start()
        self.assertEqual(len(processes), 3)
        self.assertEqual(services.problem(), '')
        processes[0].code = -9
        self.assertIn('relay has ended', services.problem())
        services.stop()
        self.assertEqual(signals, [(0, signal.SIGINT), (1, signal.SIGINT), (2, signal.SIGINT)])

    def test_a_program_that_does_not_end_is_killed(self):
        signals = []

        def wait(timeout):
            if signals[-1] != signal.SIGKILL:
                raise subprocess.TimeoutExpired('x', timeout)
        services = NavServices(popen=lambda *a, **k: types.SimpleNamespace(pid=1, wait=wait, poll=lambda: None),
                               killpg=lambda pid, sig: signals.append(sig))
        services.start()
        services.stop()
        self.assertEqual(signals[:3], [signal.SIGINT, signal.SIGTERM, signal.SIGKILL])


if __name__ == '__main__':
    unittest.main()
