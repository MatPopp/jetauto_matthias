"""Size and place of boxes: 45 s of driving around two boxes on 2026-12-30 (data/box_location, from recordings/boxes/run_1230_0157). In the map
of that run they lay up to 15 cm beside their place, and one was 55 instead of 34 cm long. No ROS runs and nothing moves."""
import json
import math
import os
import unittest

import cv2
import numpy as np

from jetauto_panel.search import lidar_box
from jetauto_panel.search.detector import measure
from jetauto_panel.search.finder import CONTAINER
from jetauto_panel.search.floor import View
from jetauto_panel.search.memory import Memory, to_base
from jetauto_panel.search.search_node import CLOSED, without_held

FOLDER = os.path.join(os.path.dirname(__file__), '..', 'data', 'box_location')
CARDBOARD, GREY = (0.34, 0.27), (0.50, 0.31)                 # m, from the still images near them and from all lidar points


def turned(points, angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.asarray(points, float) @ np.array([[c, s], [-s, c]])


class Recorded(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(os.path.join(FOLDER, 'drive.json')) as f:
            cls.saved = json.load(f)
        cls.K = np.array(cls.saved['K']).reshape(3, 3)
        cls.shots = [(v['t'], *cls.look(v), tuple(v['robot'])) for v in cls.saved['views']]
        cls.scans = [(s['t'], lidar_box.points(s['ranges'], cls.saved['angle_min'], cls.saved['step']), tuple(s['robot']))
                     for s in cls.saved['scans']]

    @classmethod
    def look(cls, v):
        """(finds, view)"""
        depth = cv2.imread(os.path.join(FOLDER, v['name'] + '_depth.png'), cv2.IMREAD_UNCHANGED).astype(float)
        view, regions = View(without_held(depth, v['gripper']), cls.K, np.array(v['servos'])), []
        for r in v['regions']:
            mask = np.zeros(depth.shape, np.uint8)
            cv2.fillPoly(mask, [np.array(c, np.int32) for c in r['contours']], 1)
            regions.append((mask > 0, r['score'], r['label']))
        return measure(regions, view, None, v['gripper'] > CLOSED), view

    def drive(self, lidar=True, each=lambda memory, pose: None):
        memory = Memory()
        events = [(t, 1, i) for i, (t, *_) in enumerate(self.shots)] + [(t, 0, i) for i, (t, *_) in enumerate(self.scans)] * lidar
        for _, camera, i in sorted(events):
            if camera:
                _, finds, view, pose = self.shots[i]
                memory.update(finds, view, pose)
            else:
                memory.follow(*self.scans[i][1:])
            each(memory, pose if camera else self.scans[i][2])
        return memory


def boxes(memory):
    """{the size it should have: mark}"""
    found = [e for e in memory.noted() if e.kind == CONTAINER]
    return {min((CARDBOARD, GREY), key=lambda s: abs(s[0] - e.size[0])): e for e in found}, len(found)


class Boxes(Recorded):
    def test_what_is_behind_a_box_is_none_of_it(self):
        """The regions of the network reach some pixels beyond the far edge."""
        sizes = [f.size[0] for _, finds, *_ in self.shots for f in finds if f.kind == CONTAINER and 190 < f.height < 210 and not f.cut_off]
        self.assertGreater(len(sizes), 8)
        self.assertLess(np.median(sizes), 360)
        self.assertLess(np.mean(np.array(sizes) > 380), 0.2)                         # half of these views, before

    def test_size_and_number(self):
        for lidar in (True, False):
            marks, count = boxes(self.drive(lidar))
            self.assertEqual((count, len(marks)), (2, 2))
            for size, entry in marks.items():
                np.testing.assert_allclose(entry.size, size, atol=0.025)

    def test_they_never_grow(self):
        def check(memory, _):
            for e in memory.noted():
                self.assertLess(e.size[0], 0.56 if e.height > 0.215 or e.kind != CONTAINER else 0.38)
        self.drive(each=check)

    def test_the_lidar_keeps_them_in_place(self):
        """How far the marks are from the walls that the lidar sees, in the frame of the robot."""
        def apart(lidar):
            off = []

            def check(memory, pose):
                points = min(self.scans, key=lambda s: math.dist(s[2], pose))
                if math.dist(points[2], pose) > 0.02:
                    return
                for size, e in boxes(memory)[0].items():
                    axes = e.axes()
                    center, turn = to_base([e.center], pose)[0] / 1000, math.atan2(axes[0, 1], axes[0, 0]) - pose[2]
                    along = np.ptp(e.outline @ axes.T, axis=0)
                    fit = lidar_box.fit(points[1], center, turn, along)
                    if fit and fit[2] > 1:
                        off.append(math.dist(fit[0], center))
            self.drive(lidar, check)
            self.assertGreater(len(off), 9)
            return np.median(off)
        with_lidar, without = apart(True), apart(False)
        self.assertLess(with_lidar, 0.02)
        self.assertLess(with_lidar, 0.6 * without)

    def test_two_toys_are_no_box(self):
        for v in self.saved['toys']:
            low = [f for f in self.look(v)[0] if f.kind == CONTAINER and f.height < 100]
            self.assertEqual(low, [], v['name'])


class Walls(unittest.TestCase):
    """lidar_box.fit() with a box as large as the cardboard one, 1 m ahead."""
    SIZE, CENTER, TURN = (0.34, 0.27), np.array([1.0, 0.1]), 0.5

    def seen(self, center=CENTER, turn=TURN, size=SIZE, noise=0.002):
        """Points on the walls that face the lidar, one every 0.9 deg."""
        rng, found = np.random.default_rng(1), []
        half = np.array(size) / 2
        for angle in np.arange(-0.6, 0.6, math.radians(0.9)):
            ray = np.array([math.cos(angle), math.sin(angle)])
            start, way = turned([-np.asarray(center)], -turn)[0], turned([ray], -turn)[0]
            with np.errstate(divide='ignore'):
                a, b = (-half - start) / way, (half - start) / way
            near, far = np.minimum(a, b).max(), np.maximum(a, b).min()
            if near < far:
                found.append(ray * (near + rng.normal(0, noise)))
        return np.array(found)

    def test_place_and_turn(self):
        place, turn, sides = lidar_box.fit(self.seen(), self.CENTER + [0.05, -0.04], self.TURN + 0.08, self.SIZE)
        self.assertEqual(sides, 2)
        self.assertLess(math.dist(place, self.CENTER), 0.006)
        self.assertAlmostEqual(turn, self.TURN, delta=0.03)

    def test_with_one_wall_the_camera_tells_the_rest(self):
        """Only the front is seen: the distance comes from the lidar, the place along the wall stays."""
        points = np.c_[np.full(15, 0.85), np.linspace(-0.06, 0.06, 15)]
        place, _, sides = lidar_box.fit(points, (1.04, 0.03), 0.0, (0.27, 0.34))
        self.assertEqual(sides, 1)
        self.assertAlmostEqual(place[0], 0.985, delta=0.005)
        self.assertAlmostEqual(place[1], 0.03, delta=0.01)

    def test_what_is_no_such_box(self):
        self.assertIsNone(lidar_box.fit(self.seen()[:6], self.CENTER, self.TURN, self.SIZE))             # too few points
        self.assertIsNone(lidar_box.fit(np.zeros((0, 2)), self.CENTER, self.TURN, self.SIZE))
        self.assertIsNone(lidar_box.fit(self.seen(center=(1.0, 0.45)), self.CENTER, self.TURN, self.SIZE))   # another box
        rough = self.CENTER + np.random.default_rng(0).uniform(-0.2, 0.2, (60, 2))
        self.assertIsNone(lidar_box.fit(rough, self.CENTER, self.TURN, self.SIZE))

    def test_two_equal_boxes_side_by_side_stay_two(self):
        """The mark of one does not go to the other, when only that is still there."""
        memory = Memory()
        mark = lambda i, y: dict(id=i, kind=CONTAINER, x=1.0, y=y, outline=[[1 + a, y + b] for a, b in
                                 ((-.135, -.17), (.135, -.17), (.135, .17), (-.135, .17))], size=[0.34, 0.27], height=0.2)
        memory.load([mark(1, -0.36), mark(2, 0.36)])
        both = np.vstack([self.seen((1.0, y), 0.0, (0.27, 0.34)) for y in (-0.33, 0.39)])            # the map has moved by 3 cm
        for _ in range(3):
            memory.follow(both, (0.0, 0.0, 0.0))
        self.assertEqual([round(float(e.center[1]), 2) for e in memory.entries], [-0.33, 0.39])
        memory.load([mark(1, -0.18), mark(2, 0.18)])
        memory.follow(self.seen((1.0, 0.18), 0.0, (0.27, 0.34)), (0.0, 0.0, 0.0))
        self.assertEqual([round(float(e.center[1]), 2) for e in memory.entries], [-0.18, 0.18])


if __name__ == '__main__':
    unittest.main()
