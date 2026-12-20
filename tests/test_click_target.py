"""Position of a clicked pixel in robot coordinates (scripts/click_target.py). No ROS and nothing moves."""
import os
import sys
import unittest

import cv2
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
import arm_geometry as geo
from click_target import DEPTH, FLOOR, NONE, describe, label, locate
from grip_suggestion import load_scene

IMAGING = (521, 361, 310, 72, 515)
LOOKING_FORWARD = (500, 560, 300, 230, 515)        # servo 2 - 4 turned so that the camera looks ahead
K = np.array([[418.2, 0, 316.0], [0, 418.9, 190.6], [0, 0, 1.0]])
W, H = 640, 400


def render_depth(pulses, objects=()):
    """What the camera would see of a flat floor and boxes (x0, x1, y0, y1, height) in base_link, in mm."""
    pose = geo.camera_pose(pulses)
    u, v = np.meshgrid(np.arange(W), np.arange(H))
    rays = pose[:3, :3] @ np.stack([(u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u, float)])\
        .reshape(3, -1)
    depth = np.zeros(H * W)
    down = rays[2] < -1e-3
    t = np.where(down, (geo.FLOOR_Z - pose[2, 3]) / np.where(down, rays[2], -1), 0)
    depth[down] = t[down]                                     # rays[z camera] = 1, so t is the depth
    for x0, x1, y0, y1, height in objects:
        top = geo.FLOOR_Z + height
        t = np.where(rays[2] < -1e-3, (top - pose[2, 3]) / np.where(rays[2] < -1e-3, rays[2], -1), 0)
        x, y = pose[0, 3] + rays[0] * t, pose[1, 3] + rays[1] * t
        hit = (rays[2] < -1e-3) & (x >= x0) & (x <= x1) & (y >= y0) & (y <= y1) & (t > 0) & ((depth == 0) | (t < depth))
        depth[hit] = t[hit]
    depth[(depth > 2000) | (depth < 150)] = 0
    return depth.reshape(H, W)


def pixel_of(point, pulses):
    pose = geo.camera_pose(pulses)
    c = pose[:3, :3].T @ (np.asarray(point, float) - pose[:3, 3])
    return K[0, 0] * c[0] / c[2] + K[0, 2], K[1, 1] * c[1] / c[2] + K[1, 2]


class Locate(unittest.TestCase):
    def test_floor_from_depth_at_any_arm_pose(self):
        for pulses in (IMAGING, LOOKING_FORWARD, (400, 600, 350, 250, 515)):
            depth = render_depth(pulses)
            for target in ((240, 0), (260, 60), (230, -70), (300, 20)):
                u, v = pixel_of((*target, geo.FLOOR_Z), pulses)
                if not (5 < u < W - 5 and 5 < v < H - 5) or depth[int(v), int(u)] == 0:
                    continue
                spot = locate(u, v, depth, K, pulses)
                self.assertEqual(spot.source, DEPTH, msg=f'{pulses} {target}')
                np.testing.assert_allclose(spot.point[:2], target, atol=3, err_msg=f'{pulses} {target}')
                self.assertAlmostEqual(spot.height, 0, delta=3)

    def test_box_on_the_floor(self):
        depth = render_depth(IMAGING, [(210, 250, 20, 60, 30)])         # 4 x 4 cm, 3 cm high
        u, v = pixel_of((230, 40, geo.FLOOR_Z + 30), IMAGING)
        spot = locate(u, v, depth, K, IMAGING)
        self.assertEqual(spot.source, DEPTH)
        self.assertAlmostEqual(spot.height, 30, delta=2)
        self.assertAlmostEqual(spot.forward, 230, delta=3)
        self.assertAlmostEqual(spot.left, 40, delta=3)
        self.assertFalse(spot.edge)
        self.assertAlmostEqual(spot.ground_distance, np.hypot(230, 40), delta=3)
        self.assertAlmostEqual(spot.bearing, np.degrees(np.arctan2(40, 230)), delta=1)

    def test_a_sloping_floor_is_no_edge(self):
        depth = render_depth(LOOKING_FORWARD)               # far away, seen at a shallow angle
        for v in (150, 250, 350):
            spot = locate(320, v, depth, K, LOOKING_FORWARD)
            if spot.source == DEPTH:
                self.assertFalse(spot.edge, msg=f'row {v}: spread {spot.spread:.1f} mm at {spot.depth:.0f} mm')
                self.assertAlmostEqual(spot.height, 0, delta=max(3, 0.01 * spot.depth))

    def test_edge_is_flagged(self):
        depth = render_depth(IMAGING, [(210, 250, 20, 60, 30)])
        u, v = pixel_of((250, 40, geo.FLOOR_Z + 30), IMAGING)            # right at the edge of the box
        self.assertTrue(locate(u, v, depth, K, IMAGING).edge)

    def test_guess_without_depth(self):
        depth = render_depth(IMAGING)
        u, v = pixel_of((250, -30, geo.FLOOR_Z), IMAGING)
        depth[:] = 0                                                       # no readings at all
        spot = locate(u, v, depth, K, IMAGING)
        self.assertEqual(spot.source, FLOOR)
        np.testing.assert_allclose(spot.point[:2], (250, -30), atol=1)
        self.assertAlmostEqual(spot.height, 0, delta=0.5)
        self.assertIn('GUESS', describe(spot))
        self.assertIn('guess', label(spot))
        self.assertEqual(locate(u, v, None, K, IMAGING).source, FLOOR)

    def test_few_readings_are_not_believed(self):
        depth = render_depth(IMAGING)
        u, v = pixel_of((250, -30, geo.FLOOR_Z), IMAGING)
        x, y = int(round(u)), int(round(v))
        window = depth[y - 3:y + 4, x - 3:x + 4].copy()
        depth[y - 3:y + 4, x - 3:x + 4] = 0
        depth[y, x - 1:x + 1] = window[3, 2:4]                              # 2 of 49 pixels
        self.assertEqual(locate(u, v, depth, K, IMAGING).source, FLOOR)

    def test_horizon(self):
        spot = locate(320, 5, None, K, LOOKING_FORWARD)                    # looks above the floor
        if spot.source != NONE:
            spot = locate(320, -2000, None, K, LOOKING_FORWARD)
        self.assertEqual(spot.source, NONE)
        self.assertIn('No position', describe(spot))
        self.assertEqual(label(spot), '?')

    def test_depth_image_of_another_size(self):
        depth = render_depth(IMAGING)
        u, v = pixel_of((240, 0, geo.FLOOR_Z), IMAGING)
        small = cv2.resize(depth, (320, 200), interpolation=cv2.INTER_NEAREST)
        spot = locate(u, v, small, K, IMAGING, image_size=(W, H))
        np.testing.assert_allclose(spot.point[:2], (240, 0), atol=4)

    def test_text(self):
        depth = render_depth(IMAGING, [(210, 250, 20, 60, 30)])
        u, v = pixel_of((230, 40, geo.FLOOR_Z + 30), IMAGING)
        text = describe(locate(u, v, depth, K, IMAGING))
        for part in ('cm forward', 'cm left', 'Distance', 'Height 30 mm above the floor', 'From depth'):
            self.assertIn(part, text)
        self.assertIn('arm was moving', describe(locate(u, v, depth, K, IMAGING), moving=True))


class ExampleScene(unittest.TestCase):
    """The saved image, taken at the imaging position: a red cube of about 3 cm and the floor around it."""

    def setUp(self):
        _, self.depth, self.K = load_scene(os.path.join(ROOT, 'data', 'example_scene'))

    def test_floor_and_cube(self):
        for u, v in ((60, 350), (560, 350), (200, 330)):
            self.assertAlmostEqual(locate(u, v, self.depth, self.K, IMAGING).height, 0, delta=4, msg=(u, v))
        cube = locate(333, 235, self.depth, self.K, IMAGING)               # middle of the red cube's top
        self.assertEqual(cube.source, DEPTH)
        self.assertGreater(cube.height, 24)
        self.assertLess(cube.height, 36)


if __name__ == '__main__':
    unittest.main()
