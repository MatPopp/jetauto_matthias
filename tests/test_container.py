"""Finding the rim of a container (grip/container.py): saved scene and simulated boxes. No ROS and nothing moves."""
import json
import math
import os
import time
import unittest

import cv2
import numpy as np

from helpers import H, IMAGING, K, W, pixel_of, render_solids
from jetauto_panel.arm import geometry as geo
from jetauto_panel.grip.container import NoRim, describe, find_rim
from jetauto_panel.grip.suggestion import load_scene

SCENE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data', 'container_scene')
# outline in the image; height of the rim and opening read from the depth image by eye, mm
CONTAINERS = {
    'tall box': ([(75, 130), (110, 107), (250, 108), (255, 125), (255, 222), (90, 228)], 213, 250),
    'organiser': ([(322, 115), (345, 97), (585, 108), (590, 125), (570, 205), (400, 175), (330, 165)], 215, 280),
    'bowl': ([(262, 225), (300, 212), (345, 225), (345, 250), (325, 272), (285, 272)], 65, 130),
    'pan': ([(10, 250), (60, 230), (125, 235), (130, 265), (90, 300), (20, 305)], 62, 200),
    'small box': ([(420, 215), (440, 212), (580, 245), (585, 290), (565, 385), (395, 335), (395, 260)], 117, 160)}


class SavedScene(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        _, cls.depth, cls.K = load_scene(SCENE)
        with open(os.path.join(SCENE, 'servos.json')) as f:
            servos = json.load(f)
        cls.pulses = np.array([servos[str(i)] for i in range(1, 6)], float)

    def find(self, x, y, **kwargs):
        return find_rim(x, y, self.depth, self.K, self.pulses, **kwargs)

    def test_a_click_anywhere_on_the_container(self):
        for name, (outline, height, opening) in CONTAINERS.items():
            mask = np.zeros(self.depth.shape, np.uint8)
            cv2.fillPoly(mask, [np.array(outline)], 1)
            ys, xs = np.nonzero(mask)
            pick = np.random.default_rng(1).choice(len(xs), 100, replace=False)
            right = 0
            for x, y in zip(xs[pick], ys[pick]):
                try:
                    rim = self.find(x, y)
                except NoRim:
                    continue
                right += abs(rim.height - height) < 25 and rim.opening is not None and abs(rim.opening - opening) < 40
            self.assertGreaterEqual(right, 95 if name != 'small box' else 90, name)     # it has a raised flap

    def test_front_and_inside_give_the_same_rim(self):
        front, inside = self.find(170, 180), self.find(180, 115)
        self.assertEqual((front.on_inside, inside.on_inside), (False, True))
        self.assertAlmostEqual(front.height, inside.height, delta=5)
        self.assertAlmostEqual(front.distance, inside.distance, delta=10)

    def test_floor(self):
        for x, y in ((280, 160), (500, 50)):
            with self.assertRaises(NoRim):
                self.find(x, y)
        self.assertAlmostEqual(self.find(230, 350).height, 210, delta=15)      # the box behind that spot

    def test_floor_beside_a_container(self):
        for x, y in ((205, 262), (370, 262)):              # left and right of the bowl
            try:
                height = self.find(x, y).height
            except NoRim:
                continue
            self.assertGreater(height, 90, (x, y))         # not the bowl; a box behind that spot is fine

    def test_no_depth(self):
        with self.assertRaises(NoRim):
            find_rim(170, 180, None, self.K, self.pulses)
        with self.assertRaises(NoRim):
            find_rim(170, 180, np.zeros_like(self.depth), self.K, self.pulses)

    def test_rgb_image_of_another_size(self):
        scaled = self.K * [[2], [2], [1]]
        rim = find_rim(340, 360, self.depth, scaled, self.pulses, image_size=(1280, 800))
        same = self.find(170, 180)
        self.assertAlmostEqual(rim.height, same.height, delta=0.1)
        self.assertAlmostEqual(rim.pixels[0][0], 2 * same.pixels[0][0], delta=0.1)

    def test_fast(self):
        times = []
        for x in (120, 200, 300, 450, 500):
            started = time.perf_counter()
            self.find(x, 235)
            times.append(time.perf_counter() - started)
        self.assertLess(min(times), 0.1)


class Simulated(unittest.TestCase):
    PULSES = (500, 450, 340, 264, 500)

    def box(self, front=600, deep=150, height=80, wall=6, side=100):
        """Four walls."""
        back = front + deep
        return [(front, front + wall, -side, side, height), (back - wall, back, -side, side, height),
                (front, back, -side, -side + wall, height), (front, back, side - wall, side, height)]

    def test_known_box(self):
        depth = render_solids(self.PULSES, self.box())
        u, v = pixel_of((603, 0, geo.FLOOR_Z + 80), self.PULSES)
        self.assertTrue(0 < u < W and 0 < v < H)
        rim = find_rim(u, v + 6, depth, K, self.PULSES)
        self.assertAlmostEqual(rim.height, 80, delta=6)
        self.assertAlmostEqual(rim.point[0], 603, delta=12)
        self.assertAlmostEqual(math.degrees(rim.direction), 0, delta=4)
        self.assertAlmostEqual(rim.opening, 145, delta=15)
        self.assertIn('Container', describe(rim))

    def test_seen_steeply_from_above(self):
        """The robot stands right in front of a low box."""
        depth = render_solids(IMAGING, self.box(front=220, deep=90, height=60, side=50))
        rim = find_rim(*pixel_of((223, 0, geo.FLOOR_Z + 60), IMAGING), depth, K, IMAGING)
        self.assertAlmostEqual(rim.height, 60, delta=6)
        self.assertAlmostEqual(rim.opening, 90, delta=15)

    def test_edge_only(self):
        depth = render_solids(self.PULSES, [(600, 640, -200, 200, 60)])
        u, v = pixel_of((620, 0, geo.FLOOR_Z + 60), self.PULSES)
        rim = find_rim(u, v, depth, K, self.PULSES)
        self.assertIsNone(rim.opening)
        self.assertAlmostEqual(rim.height, 60, delta=6)
        self.assertIn('Edge', describe(rim))

    def test_flat_things_are_no_edge(self):
        depth = render_solids(self.PULSES, [(600, 640, -200, 200, 15)])
        u, v = pixel_of((620, 0, geo.FLOOR_Z + 15), self.PULSES)
        with self.assertRaises(NoRim):
            find_rim(u, v, depth, K, self.PULSES)


if __name__ == '__main__':
    unittest.main()
