"""Ending the vendor's programs that the panel does not use (robot/services.py)."""
import re
import signal
import unittest
from unittest import mock

from jetauto_panel.robot import services


class StopUnused(unittest.TestCase):
    def setUp(self):
        self.now, self.sent = 0.0, []
        quiet = mock.patch.object(services, '_log')
        quiet.start()
        self.addCleanup(quiet.stop)

    def sleep(self, seconds):
        self.now += seconds

    def run_with(self, find, kill=None):
        services.stop_unused(20.0, find, kill or (lambda pid, sig: self.sent.append((pid, sig))),
                             lambda: self.now, self.sleep)

    def test_one_that_starts_later_and_ends_at_once(self):
        self.run_with(lambda: [7] if self.now >= 4 and not self.sent else [])
        self.assertEqual(self.sent, [(7, signal.SIGINT)])

    def test_one_that_does_not_listen(self):
        self.run_with(lambda: [] if (7, signal.SIGKILL) in self.sent else [7])
        self.assertEqual(self.sent, [(7, signal.SIGINT), (7, signal.SIGKILL)])

    def test_already_gone_or_not_ours(self):
        self.run_with(lambda: [7], mock.Mock(side_effect=ProcessLookupError))
        self.now = 0.0
        self.run_with(lambda: [7], mock.Mock(side_effect=PermissionError))
        self.assertEqual(self.now, 0.0)

    def test_only_these_programs(self):
        lib = '/usr/bin/python3 /home/ubuntu/ros2_ws/install/example/lib/example/'
        for line, wanted in ((lib + 'yolo_node --ros-args', True), (lib + 'self_driving', True),
                             (lib + 'self_driving_other', False), ('ros2 launch example self_driving.launch.py', False),
                             ('less yolo_node.py', False)):
            self.assertEqual(bool(re.search(services.UNUSED, line)), wanted, line)


if __name__ == '__main__':
    unittest.main()
