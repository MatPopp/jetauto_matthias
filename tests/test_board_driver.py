"""A servo or the whole board driver that does not answer. No ROS, no robot, no serial port."""
import importlib.util
import pathlib
import queue
import struct
import sys
import threading
import time
import types
import unittest

import helpers
from jetauto_panel.arm.mover import ArmMover, MotionError
from jetauto_panel.robot.board_watch import NO_ANSWER, BoardWatch

SDK = pathlib.Path.home() / 'ros2_ws/src/driver/ros_robot_controller/ros_robot_controller/ros_robot_controller_sdk.py'


def reply(servo, position, cmd=0x05, success=0):
    return struct.pack('<BBbh', servo, cmd, success, position)


@unittest.skipUnless(SDK.exists(), "Hiwonder's driver is not installed")
class ServoQuery(unittest.TestCase):
    """Hiwonder's SDK, changed: a lost reply must not block the driver."""

    def setUp(self):
        saved = sys.modules.get('serial')
        sys.modules['serial'] = types.ModuleType('serial')
        try:
            spec = importlib.util.spec_from_file_location('sdk_under_test', SDK)
            sdk = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(sdk)
        finally:
            if saved is None:
                del sys.modules['serial']
            else:
                sys.modules['serial'] = saved
        self.board = sdk.Board.__new__(sdk.Board)      # without opening the port
        self.board.servo_read_lock = threading.Lock()
        self.board.bus_servo_queue = queue.Queue(maxsize=1)
        self.board.pwm_servo_queue = queue.Queue(maxsize=1)
        self.answers = {}                              # servo: [(delay, data)]
        self.board.buf_write = self.write

    def write(self, func, data):
        for delay, answer in self.answers.get(data[1], []):
            threading.Timer(delay, self.board.packet_report_serial_servo, (answer,)).start()

    def test_answer(self):
        self.answers = {3: [(0.01, reply(3, 339))]}
        self.assertEqual(self.board.bus_servo_read_position(3), [339])

    def test_lost_reply_costs_one_query_only(self):
        self.answers = {3: [(0.01, reply(3, 339))]}
        started = time.monotonic()
        self.assertIsNone(self.board.bus_servo_read_position(2))
        self.assertLess(time.monotonic() - started, 0.4)
        self.assertEqual(self.board.bus_servo_read_position(3), [339])

    def test_late_reply_is_not_taken_for_the_next_servo(self):
        late = self.board.SERVO_REPLY_TIMEOUT
        self.answers = {2: [(late + 0.03, reply(2, 207))], 3: [(0.08, reply(3, 339))]}
        self.assertIsNone(self.board.bus_servo_read_position(2))
        self.assertEqual(self.board.bus_servo_read_position(3), [339])      # 2 answers while 3 is waited for
        self.board.bus_servo_queue.put(reply(2, 207))                       # and one that lies there already
        self.assertEqual(self.board.bus_servo_read_position(3), [339])

    def test_failed_and_broken_replies(self):
        self.answers = {3: [(0.01, reply(3, 0, success=-1))], 4: [(0.01, b'\x04\x05')]}
        self.assertIsNone(self.board.bus_servo_read_position(3))
        self.assertIsNone(self.board.bus_servo_read_position(4))

    def test_any_servo(self):
        self.answers = {254: [(0.01, struct.pack('<BBbB', 7, 0x12, 0, 7))]}
        self.assertEqual(self.board.bus_servo_read_id(), [7])


class Message(unittest.TestCase):
    def test_driver_silent(self):
        arm = helpers.FakeArm()
        arm.query_servo_positions = lambda ids, callback: None
        with self.assertRaises(MotionError) as e:
            ArmMover(arm).read()
        self.assertEqual(str(e.exception), NO_ANSWER)

    def test_one_servo_silent(self):
        arm = helpers.FakeArm()
        state = [types.SimpleNamespace(position=[] if i == 2 else [500]) for i in range(1, 6)]
        answer = types.SimpleNamespace(result=lambda: types.SimpleNamespace(success=True, state=state))
        arm.query_servo_positions = lambda ids, callback: callback(answer)
        with self.assertRaises(MotionError) as e:
            ArmMover(arm).read()
        self.assertEqual(str(e.exception), 'No position from servo 2')


class Watch(unittest.TestCase):
    def test_reports_silence_and_recovery(self):
        alive, texts = threading.Event(), []
        alive.set()
        watch = BoardWatch(lambda answered: alive.is_set() and answered(), texts.append)
        watch.PERIOD, watch.PATIENCE = 0.02, 0.15
        watch.start()
        self.addCleanup(watch.stop)
        time.sleep(0.4)
        self.assertEqual(texts, [])
        alive.clear()
        time.sleep(0.4)
        self.assertEqual(texts, [NO_ANSWER])
        alive.set()
        time.sleep(0.2)
        self.assertEqual(texts, [NO_ANSWER, ''])


if __name__ == '__main__':
    unittest.main()
