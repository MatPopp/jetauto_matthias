"""The 2D map with simulated ROS messages. Nothing real is moved or read."""
import math
import types
import unittest

import numpy as np

from jetauto_panel.navigation import conversions as conv

try:
    from jetauto_panel.navigation import map_widget as mw
except ImportError:
    mw = None


def ns(**kwargs):
    return types.SimpleNamespace(**kwargs)


def pose_msg(x, y, yaw):
    return ns(position=ns(x=x, y=y, z=0.0), orientation=ns(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))


def matrix(x, y, yaw):
    p = pose_msg(x, y, yaw)
    return conv.pose_matrix(p.position, p.orientation)


def grid(cells, x=0.0, y=0.0, yaw=0.0, res=0.05):
    cells = np.asarray(cells)
    return ns(info=ns(width=cells.shape[1], height=cells.shape[0], resolution=res, origin=pose_msg(x, y, yaw)),
              data=cells.ravel().tolist())


def value_at(image, x, y):
    res = image.width / image.cells.shape[1]
    return image.cells[int((y - image.y) / res), int((x - image.x) / res)]


class Conversions(unittest.TestCase):
    CELLS = np.array([[0, 0, 100], [-1, 0, 0]])            # wall at the right end of the row with the smallest y

    def test_grid(self):
        image = conv.grid_image(grid(self.CELLS, x=-1.0, y=2.0))
        self.assertEqual((image.x, image.y), (-1.0, 2.0))
        self.assertAlmostEqual(image.width, 0.15)
        self.assertAlmostEqual(image.height, 0.10)
        self.assertEqual(value_at(image, -1 + 0.125, 2.025), 100)
        self.assertEqual(value_at(image, -1 + 0.025, 2.075), conv.UNKNOWN)
        self.assertEqual(value_at(image, -1 + 0.025, 2.025), 0)

    def test_turned_grid(self):
        for yaw in (math.pi / 2, 0.5, -2.0):
            image = conv.grid_image(grid(np.kron(self.CELLS, np.ones((8, 8), int)), x=1.0, y=-1.0, yaw=yaw))
            # the middle of each block of cells is where the turned origin puts it
            for (cx, cy), value in (((1.0, 0.2), 100), ((0.2, 0.6), conv.UNKNOWN), ((0.2, 0.2), 0)):
                x, y = conv.place([(cx, cy)], matrix(1.0, -1.0, yaw))[0]
                self.assertEqual(value_at(image, x, y), value, msg=f'{yaw} {cx} {cy}')

    def test_empty_grid(self):
        self.assertIsNone(conv.grid_image(ns(info=ns(width=0, height=0), data=[])))

    def test_scan(self):
        msg = ns(ranges=[1.0, float('inf'), 2.0, float('nan'), 0.01, 99.0], angle_min=0.0, angle_increment=math.pi / 4,
                 range_min=0.05, range_max=12.0)
        np.testing.assert_allclose(conv.scan_points(msg), [(1, 0), (0, 2)], atol=1e-9)

    def test_pose(self):
        pose = matrix(1, 2, math.pi / 2)
        self.assertAlmostEqual(conv.yaw_of(pose), math.pi / 2)
        np.testing.assert_allclose(conv.place([(1, 0)], pose), [(1, 3)], atol=1e-9)

    def test_lidar_mounted_upside_down(self):
        upside_down = conv.pose_matrix(ns(x=0, y=0, z=0), ns(x=1.0, y=0.0, z=0.0, w=0.0))
        np.testing.assert_allclose(conv.place([(1, 0.5)], upside_down), [(1, -0.5)], atol=1e-9)

    def test_nose_is_in_front(self):
        self.assertGreater(conv.NOSE[0, 0], abs(conv.NOSE[1:, 0]).max())


class FakeSource:
    def __init__(self):
        self.mapping, self.pose, self.points = False, matrix(1, 0, 0), np.array([(2.0, 0.0)])
        self.number, self.image = 0, None

    def map_image(self):
        return self.number, self.image

    def frame(self):
        return 'map' if self.mapping else 'odom'

    def robot(self, frame):
        return self.pose

    def scan_in(self, frame):
        return self.points


@unittest.skipIf(mw is None, 'ROS 2 is not sourced')
class Widget(unittest.TestCase):
    def setUp(self):
        self.source = FakeSource()
        self.widget = mw.MapWidget(self.source)

    def start_mapping(self):
        self.source.mapping = True
        self.source.number, self.source.image = 1, conv.grid_image(grid(np.zeros((40, 80), int), x=-1, y=-1))
        for _ in range(mw.MapWidget.MAP_EVERY):
            self.widget.update()

    def test_without_map(self):
        self.assertIn(mw.NO_MAP, self.widget.text.object)
        self.assertIn('x 1.00 m', self.widget.text.object)
        self.assertEqual(len(self.widget.body_data.data['x']), 4)
        self.assertEqual(self.widget.x_range.start, 1 - mw.MapWidget.AROUND)

    def test_map_arrives_and_is_visible(self):
        self.start_mapping()
        self.assertTrue(self.widget.text.object.startswith(mw.MAPPING))
        self.assertEqual(self.widget.map_data.data['image'][0].shape, (40, 80))
        self.assertLess(self.widget.x_range.start, -1)
        self.assertGreater(self.widget.x_range.end, 3)
        self.assertAlmostEqual(self.widget.x_range.end - self.widget.x_range.start,
                               self.widget.y_range.end - self.widget.y_range.start)

    def test_zoom_stays_when_the_map_grows(self):
        self.start_mapping()
        self.widget.x_range.start = -0.5
        self.source.number, self.source.image = 2, conv.grid_image(grid(np.zeros((90, 90), int), x=-2, y=-2))
        for _ in range(mw.MapWidget.MAP_EVERY):
            self.widget.update()
        self.assertEqual(self.widget.map_data.data['image'][0].shape, (90, 90))
        self.assertEqual(self.widget.x_range.start, -0.5)

    def test_mapping_ended(self):
        self.start_mapping()
        self.source.mapping = False
        self.widget.update()
        self.assertEqual(self.widget.text.object, mw.ENDED)
        self.assertEqual(len(self.widget.map_data.data['x']), 1)          # the map stays
        self.assertEqual(len(self.widget.body_data.data['x']), 0)         # a robot at a wrong place does not
        self.assertEqual(len(self.widget.scan_data.data['x']), 0)

    def test_nothing_known(self):
        self.source.pose = self.source.points = None
        self.widget.update()
        self.assertIn(mw.NO_ROBOT, self.widget.text.object)
        self.assertEqual(len(self.widget.scan_data.data['x']), 0)


if __name__ == '__main__':
    unittest.main()
