#!/usr/bin/env python3
# encoding: utf-8
"""Tests for scripts/grip_suggestion.py, mostly on synthetic scenes.

    cd ~/jetauto_matthias && .venv/bin/python -m unittest discover tests -v
"""
import math
import os
import sys
import unittest

import cv2
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
from grip_suggestion import DOUBTFUL, GOOD, NOT_GRIPPABLE, draw_grips, load_scene, suggest_grips  # noqa: E402

F, W, H = 420.0, 640, 400
K = np.array([[F, 0, W / 2], [0, F, H / 2], [0, 0, 1]])
BACKGROUNDS = ('near', 'far', 'tilted', 'missing')


def box(w, h, at=(0, 0), angle=0):
    """Corners in mm around the image center."""
    a = math.radians(angle)
    r = np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
    return np.array([[-w, -h], [w, -h], [w, h], [-w, h]]) / 2 @ r + at


def disc(d, at=(0, 0)):
    t = np.linspace(0, 2 * np.pi, 60, endpoint=False)
    return np.stack([np.cos(t), np.sin(t)], 1) * d / 2 + at


def scene(shapes, background='near', top=220.0, height=20.0, shadow=3, seed=0, color=(40, 60, 190)):
    """shapes: list of (list of polygons in mm). One object per entry, its top is `top` mm from the camera."""
    rng = np.random.default_rng(seed)
    u = np.arange(W)[None, :].repeat(H, 0)
    floor = {'near': np.full((H, W), top + height), 'far': np.full((H, W), 1500.0),
             'tilted': top + height + (u - W / 2) * 0.03, 'missing': np.zeros((H, W))}[background]
    depth = floor.copy()
    rgb = np.full((H, W, 3), (90, 150, 170), np.uint8)
    for polygons in shapes:
        mask = np.zeros((H, W), np.uint8)
        for polygon in polygons:
            cv2.fillPoly(mask, [np.round(polygon * F / top + (W / 2, H / 2)).astype(np.int32)], 1)
        if shadow:  # no readings around the edges, as with the real camera
            depth[cv2.dilate(mask, np.ones((2 * shadow + 1,) * 2, np.uint8)) > 0] = 0
        depth[mask > 0] = top
        rgb[mask > 0] = color
    noisy = np.where(depth > 0, np.round(depth + rng.normal(0, 0.5, depth.shape)), 0).astype(np.uint16)
    return np.clip(rgb + rng.normal(0, 5, rgb.shape), 0, 255).astype(np.uint8), noisy


def offset_mm(grip, at=(0, 0), top=220.0):
    return math.hypot((grip.center[0] - W / 2) * top / F - at[0], (grip.center[1] - H / 2) * top / F - at[1])


def turn(a, b):
    return min(abs(a - b) % 180, 180 - abs(a - b) % 180)


class Synthetic(unittest.TestCase):
    def test_bar_with_every_background(self):
        for background in BACKGROUNDS:
            for angle in (0, 35, 90):
                with self.subTest(background=background, angle=angle):
                    result = suggest_grips(*scene([[box(90, 18, angle=angle)]], background), K)
                    best = result.grips[0]
                    self.assertEqual(len(result.objects), 1)
                    self.assertLess(offset_mm(best), 5)
                    self.assertLess(turn(best.angle, angle + 90), 8)
                    self.assertAlmostEqual(best.width, 18, delta=2.5)
                    self.assertEqual(best.rating, DOUBTFUL if background == 'missing' else GOOD)

    def test_sizes(self):
        for size in (3, 5, 10, 20, 30, 40, 50):
            for background in ('near', 'far'):
                with self.subTest(size=size, background=background):
                    best = suggest_grips(*scene([[disc(size)]], background), K).grips[0]
                    self.assertLess(offset_mm(best), 3)
                    self.assertAlmostEqual(best.width, size, delta=max(2, 0.08 * size))
                    self.assertNotEqual(best.rating, NOT_GRIPPABLE)

    def test_low_objects(self):
        for height in (4, 8):
            with self.subTest(height=height):
                best = suggest_grips(*scene([[box(60, 15)]], height=height), K).grips[0]
                self.assertLess(offset_mm(best), 4)
                self.assertNotEqual(best.rating, NOT_GRIPPABLE)

    def test_distances(self):
        for top in (200.0, 350.0, 500.0):
            with self.subTest(top=top):
                best = suggest_grips(*scene([[box(80, 20, angle=20)]], top=top), K).grips[0]
                self.assertLess(offset_mm(best, top=top), 6)
                self.assertAlmostEqual(best.width, 20, delta=4)

    def test_without_shadow(self):
        best = suggest_grips(*scene([[box(60, 20)]], shadow=0), K).grips[0]
        self.assertLess(offset_mm(best), 4)
        self.assertEqual(best.rating, GOOD)

    def test_same_color_as_background(self):
        best = suggest_grips(*scene([[box(60, 20)]], color=(90, 150, 170)), K).grips[0]
        self.assertLess(offset_mm(best), 4)
        self.assertAlmostEqual(best.width, 20, delta=3)

    def test_center_too_wide_takes_next_best(self):
        # 70 mm disc in the middle of a 20 mm bar: the center of gravity is in the disc
        best = suggest_grips(*scene([[disc(70), box(150, 20)]]), K).grips[0]
        self.assertNotEqual(best.rating, NOT_GRIPPABLE)
        self.assertAlmostEqual(best.width, 20, delta=3)
        self.assertGreater(offset_mm(best), 35)
        self.assertLess(offset_mm(best), 60)

    def test_center_of_gravity_follows_the_width(self):
        # hammer shape: 40 x 30 mm head at the left end of a 100 x 10 mm handle
        shape = [box(40, 30, at=(-60, 0)), box(100, 10, at=(10, 0))]
        result = suggest_grips(*scene([shape]), K)
        cog = (result.objects[0].cog[0] - W / 2) * 220 / F
        self.assertLess(cog, -25)  # the middle of the shape is at -10 mm

    def test_neighbor_turns_the_grip(self):
        # square with a neighbor right beside it: fingers must not go in between
        objects = [[box(25, 25)], [box(25, 60, at=(32, 0))]]
        result = suggest_grips(*scene(objects, shadow=2), K)
        grips = [g for g in result.grips if offset_mm(g) < 10]
        self.assertTrue(grips)
        self.assertLess(turn(grips[0].angle, 90), 25)
        self.assertGreater(grips[0].scores['room'], 0.9)

    def test_label_without_depth_is_not_a_hole(self):
        rgb, depth = scene([[box(60, 28)]])
        rgb[190:210, 300:340], depth[190:210, 300:340] = 240, 0
        result = suggest_grips(rgb, depth, K)
        self.assertTrue(result.objects[0].mask[200, 320])
        self.assertAlmostEqual(result.grips[0].width, 28, delta=3)

    def test_covered_object_comes_last(self):
        rgb, depth = scene([[box(80, 22)]], height=15)
        rgb[160:240, 290:350], depth[160:240, 290:350] = (60, 130, 40), 190   # block lying across the bar
        result = suggest_grips(rgb, depth, K)
        self.assertLess(abs(result.grips[0].depth - 190), 3)
        ends = [g for g in result.grips if g.depth > 210]
        self.assertTrue(ends)
        self.assertTrue(all(g.scores['uncovered'] < 0.7 for g in ends))

    def test_tiny_objects_do_not_crash(self):
        for seed in range(5):
            rng = np.random.default_rng(seed)
            specks = [[box(*rng.uniform(1, 4, 2), at=rng.uniform(-80, 80, 2) * (1, 0.6))] for _ in range(12)]
            for shadow in (0, 2):
                suggest_grips(*scene(specks, shadow=shadow, seed=seed), K)

    def test_too_wide_still_gives_an_answer(self):
        best = suggest_grips(*scene([[box(75, 75)]]), K).grips[0]
        self.assertEqual(best.rating, NOT_GRIPPABLE)
        self.assertTrue(any('gripper opens' in p for p in best.problems))

    def test_empty_plane(self):
        for background in ('near', 'tilted'):
            with self.subTest(background=background):
                result = suggest_grips(*scene([], background), K)
                self.assertTrue(result.grips)
                self.assertTrue(all(g.rating == NOT_GRIPPABLE for g in result.grips))

    def test_no_depth_at_all(self):
        self.assertEqual(suggest_grips(*scene([], 'missing'), K).grips, [])


class ExampleScene(unittest.TestCase):
    def setUp(self):
        self.rgb, self.depth, self.K = load_scene(os.path.join(ROOT, 'data', 'example_scene'))

    def test_every_object_gets_a_grip(self):
        result = suggest_grips(self.rgb, self.depth, self.K)
        self.assertEqual(len(result.objects), 5)
        for i in range(5):
            best = next(g for g in result.grips if g.object_index == i)
            self.assertEqual(best.rating, GOOD)
        self.assertEqual(draw_grips(self.rgb, result).shape, self.rgb.shape)

    def test_background_does_not_matter(self):
        reference = suggest_grips(self.rgb, self.depth, self.K)
        floor = ~np.any([o.mask for o in reference.objects], axis=0)
        for value in (1500, 0):
            with self.subTest(background=value):
                depth = self.depth.copy()
                depth[floor & (depth > 226)] = value
                result = suggest_grips(self.rgb, depth, self.K)
                for i in range(len(reference.objects)):
                    expected = next(g for g in reference.grips if g.object_index == i)
                    near = min(math.dist(expected.center, g.center) for g in result.grips)
                    self.assertLess(near, 20)


if __name__ == '__main__':
    unittest.main()
