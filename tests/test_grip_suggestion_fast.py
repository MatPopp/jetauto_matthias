#!/usr/bin/env python3
# encoding: utf-8
"""Tests for grip/suggestion_fast.py: the same tests as for the reference, the same results, and 0.2 s.

    cd ~/jetauto_matthias && .venv/bin/python -m unittest tests.test_grip_suggestion_fast -v

The time limit is checked on this computer with nothing else heavy running (the best of several runs counts).
"""
import importlib.util
import os
import time
import unittest
from dataclasses import asdict

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
from jetauto_panel.arm import geometry as geo  # noqa: E402
from jetauto_panel.grip.plan import plan_grip  # noqa: E402
from jetauto_panel.grip import suggestion as reference  # noqa: E402
from jetauto_panel.grip import suggestion_fast as fast  # noqa: E402

TIME_LIMIT = 0.2      # s

# The tests of the reference, in a copy of that module that calls the fast version
_spec = importlib.util.spec_from_file_location('test_grip_suggestion_with_fast',
                                               os.path.join(ROOT, 'tests', 'test_grip_suggestion.py'))
base = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(base)
base.suggest_grips = fast.suggest_grips


class Synthetic(base.Synthetic):
    pass


class ExampleScene(base.ExampleScene):
    pass


def summary(result):
    return sorted((g.object_index, round(g.angle), round(g.width, 1), round(g.score, 3), g.rating)
                  for g in result.grips)


class SameAsReference(unittest.TestCase):
    def test_object_on_the_floor_is_not_joined_with_it(self):
        """A striped rope mouse, 47 mm above the floor: it was taken for a part of the floor ("too flat")."""
        rgb, depth, K = reference.load_scene(os.path.join(ROOT, 'data', 'rope_mouse_scene'))
        for suggest in (reference.suggest_grips, fast.suggest_grips):
            result = suggest(rgb, depth, K)
            mouse = [o for o in result.objects if o.mask[140, 320]]
            self.assertEqual(len(mouse), 1)
            self.assertLess(int(mouse[0].mask.sum()), 30000)                # not the floor
            grips = [g for g in result.grips if result.objects[g.object_index] is mouse[0]]
            self.assertEqual(grips[0].rating, reference.GOOD)
            self.assertGreater(grips[0].drop, 25)

    def test_flat_top_is_gripped_deep(self):
        """The nose of the mouse slipped out: 20 mm down was not below its middle."""
        rgb, depth, K = reference.load_scene(os.path.join(ROOT, 'data', 'rope_mouse_slipped_scene'))
        result = fast.suggest_grips(rgb, depth, K)
        best = reference.suggest_grips(rgb, depth, K).grips[0]
        self.assertAlmostEqual(result.grips[0].slope, best.slope, 3)
        grip = next(g for g in result.grips if result.objects[g.object_index].mask[240, 305])
        self.assertLess(grip.slope, 0.4)
        imaging = [521, 361, 310, 72, 515]
        deep = plan_grip(asdict(grip), imaging, hint=False)
        shallow = plan_grip({**asdict(grip), 'slope': 0.8}, imaging, hint=False)
        self.assertEqual((deep.problem, shallow.problem), ('', ''))
        self.assertLess(deep.target[2], shallow.target[2] - 15)
        self.assertGreater(deep.target[2], geo.FLOOR_Z + 2)

    def test_example_scene(self):
        rgb, depth, K = reference.load_scene(os.path.join(ROOT, 'data', 'example_scene'))
        a, b = reference.suggest_grips(rgb, depth, K), fast.suggest_grips(rgb, depth, K)
        self.assertEqual(len(a.objects), len(b.objects))
        self.assertEqual(summary(a), summary(b))
        for x, y in zip(a.grips, b.grips):
            self.assertEqual(x.problems, y.problems)
            np.testing.assert_allclose(x.point, y.point, atol=1e-6)
        for x, y in zip(a.objects, b.objects):
            np.testing.assert_array_equal(x.mask, y.mask)
            np.testing.assert_allclose(x.cog, y.cog, atol=1e-6)

    def test_synthetic_scenes(self):
        box, disc, scene = base.box, base.disc, base.scene
        scenes = {
            'bar': scene([[box(90, 18, angle=30)]], 'near'),
            'bar, far background': scene([[box(90, 18, angle=70)]], 'far'),
            'bar, tilted background': scene([[box(90, 18)]], 'tilted'),
            'disc, no background': scene([[disc(40)]], 'missing'),
            'two': scene([[box(60, 20, at=(-60, 0))], [disc(30, at=(50, 20))]]),
            'without shadow': scene([[box(60, 20)]], shadow=0),
            'same color': scene([[box(60, 20)]], color=(90, 150, 170)),
            'low': scene([[box(60, 15)]], height=5),
        }
        for name, (rgb, depth) in scenes.items():
            with self.subTest(name):
                a, b = reference.suggest_grips(rgb, depth, base.K), fast.suggest_grips(rgb, depth, base.K)
                self.assertEqual(len(a.objects), len(b.objects))
                self.assertEqual(summary(a), summary(b))

    def test_more_than_the_reference_looks_at_never_less(self):
        # The reference only scores a part of the finger positions. The fast one stops looking when none of the
        # rest can be better than the third grip, so its grips are at least as good
        box, disc, scene = base.box, base.disc, base.scene
        for objects in ([[disc(70), box(150, 20)]], [[box(60, 20, at=(-80, -40))], [box(40, 40, at=(0, 40))],
                                                      [disc(25, at=(80, 0))]]):
            rgb, depth = scene(objects, shadow=2)
            a, b = reference.suggest_grips(rgb, depth, base.K), fast.suggest_grips(rgb, depth, base.K)
            self.assertEqual(len(a.grips), len(b.grips))
            self.assertGreaterEqual(sum(g.score for g in b.grips), sum(g.score for g in a.grips) - 1e-6)


class Speed(unittest.TestCase):
    def test_example_scene_within_the_limit(self):
        rgb, depth, K = reference.load_scene(os.path.join(ROOT, 'data', 'example_scene'))
        fast.backend().warm_up()
        fast.suggest_grips(rgb, depth, K)
        times = []
        for _ in range(8):
            started = time.perf_counter()
            fast.suggest_grips(rgb, depth, K)
            times.append(time.perf_counter() - started)
        self.assertLess(min(times), TIME_LIMIT, f'times in ms: {[round(t * 1000) for t in times]}')

    def test_threads_give_the_same_result(self):
        # The fallback, if the worker processes cannot be used
        rgb, depth, K = reference.load_scene(os.path.join(ROOT, 'data', 'example_scene'))
        threads = fast._Backend(processes=False)
        try:
            result = fast._suggest(threads, rgb, depth, K, None)
        finally:
            threads.close()
        self.assertEqual(summary(result), summary(fast.suggest_grips(rgb, depth, K)))

    def test_images_of_another_size(self):
        # The blocks of shared memory are made again
        rgb, depth, K = reference.load_scene(os.path.join(ROOT, 'data', 'example_scene'))
        small = (rgb[:300, :500].copy(), depth[:300, :500].copy())
        fast.suggest_grips(rgb, depth, K)
        result = fast.suggest_grips(*small, K)
        self.assertTrue(result.grips)
        self.assertEqual(summary(result), summary(reference.suggest_grips(*small, K)))


if __name__ == '__main__':
    unittest.main()
