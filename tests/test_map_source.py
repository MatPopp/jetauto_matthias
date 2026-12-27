"""Which map is shown and saved: the cleaned one as long as it comes (navigation/map_source.py). Nothing is sent."""
import threading
import time
import unittest

try:
    from jetauto_panel.navigation.map_source import MapSource
except ImportError:  # ROS 2 not sourced
    MapSource = None


@unittest.skipIf(MapSource is None, 'ROS 2 is not sourced')
class CleanedMap(unittest.TestCase):
    def setUp(self):
        self.source = object.__new__(MapSource)          # without a ROS node
        self.source.lock = threading.Lock()
        self.source.map_msg, self.source.map_number, self.source.cleaned_at = None, 0, 0.0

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


if __name__ == '__main__':
    unittest.main()
