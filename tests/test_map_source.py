"""Which map is shown and saved: the cleaned one as long as it comes (navigation/map_source.py). Nothing is sent."""
import threading
import time
import unittest

import numpy as np

try:
    from sensor_msgs.msg import LaserScan

    from jetauto_panel.navigation.map_source import MapSource
except ImportError:  # ROS 2 not sourced
    MapSource = None


@unittest.skipIf(MapSource is None, 'ROS 2 is not sourced')
class CleanedMap(unittest.TestCase):
    def setUp(self):
        self.source = object.__new__(MapSource)          # without a ROS node
        self.source.lock = threading.Lock()
        self.source.map_msg, self.source.map_number, self.source.cleaned_at = None, 0, 0.0
        self.source.hold_map, self.source.maps_received = False, 0

    def test_without_the_cleaner_the_raw_map(self):
        self.source.on_map('raw')
        self.assertEqual(self.source.map_msg, 'raw')

    def test_the_cleaned_one_is_not_replaced_by_the_raw_one(self):
        self.source.on_cleaned_map('cleaned')
        self.source.on_map('raw')
        self.assertEqual(self.source.map_msg, 'cleaned')

    def test_the_raw_one_again_after_the_cleaner_has_ended(self):
        self.source.on_cleaned_map('cleaned')
        self.source.cleaned_at = time.monotonic() - MapSource.MAX_AGE - 1
        self.source.on_map('raw')
        self.assertEqual(self.source.map_msg, 'raw')


@unittest.skipIf(MapSource is None, 'needs ROS')
class ScanAndPose(unittest.TestCase):
    def test_a_scan_is_not_drawn_with_an_older_pose(self):
        def scan(second):
            msg = LaserScan(angle_min=0.0, angle_increment=0.1, range_min=0.1, range_max=10.0, ranges=[float(second)])
            msg.header.frame_id, msg.header.stamp.sec = 'lidar_frame', second
            return msg
        source = MapSource.__new__(MapSource)
        source.scans = [scan(1), scan(2), scan(3)]
        source.scan = source.scans[-1]
        source.has_scan = lambda: True
        source.lookup = lambda frame, name, stamp=None: None if stamp and stamp.nanoseconds > 2e9 else np.eye(4)
        self.assertEqual(source.scan_in('map')[0][0], 2.0)        # the pose for the third one is not here yet
        source.lookup = lambda frame, name, stamp=None: None if stamp else np.eye(4)
        self.assertEqual(source.scan_in('map')[0][0], 3.0)        # no pose for any: the newest, where the lidar is


if __name__ == '__main__':
    unittest.main()
