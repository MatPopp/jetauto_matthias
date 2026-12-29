"""Things that the depth camera hardly sees (grip/by_color.py), in pictures of the seventh run and of the grips recorded on 2026-12-28."""
import json
import math
import os
import sys
import tempfile
import types
import unittest
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'src'))

from jetauto_panel.arm import geometry as geo
from jetauto_panel.grip import by_color, grip_object, plan as planning, suggestion
from jetauto_panel.grip.grip_widget import GripWidget
from jetauto_panel.navigation import into_closest as ic

DATA = ROOT / 'data/seen_by_color'
INFO = json.loads((DATA / 'camera_info.json').read_text())
K = np.array(INFO['k']).reshape(3, 3)


def scene(name):
    return cv2.imread(str(DATA / f'{name}_rgb.jpg')), cv2.imread(str(DATA / f'{name}_depth.png'), cv2.IMREAD_UNCHANGED)


def grips(name, rgb=None, depth=None):
    """(what was found by height, what is found now)"""
    if rgb is None:
        rgb, depth = scene(name)
    before = suggestion.suggest_grips(rgb, depth, K)
    return before, by_color.add(before, rgb, depth, K)


class Found(unittest.TestCase):
    def check(self, name, middle, along, width, beside=5.0):
        """The best grip: across the thing, mm from the middle of it. middle, along: read from the picture, pixels and degrees."""
        before, after = grips(name)
        new = [g for g in after.grips if g.object_index >= len(before.objects)]
        self.assertTrue(new, 'not found')
        best = min(new, key=lambda g: math.dist(g.center, middle))
        off, a = np.subtract(best.center, middle) * best.depth / K[0, 0], math.radians(along)
        self.assertLess(abs(off @ (-math.sin(a), math.cos(a))), beside)                    # beside its long axis
        self.assertLess(abs(off @ (math.cos(a), math.sin(a))), 20.0)                       # along it that is no matter
        turned = abs(best.angle - along) % 180
        self.assertGreater(min(turned, 180 - turned), 65)
        self.assertAlmostEqual(best.width, width, delta=4)
        return best

    def test_pen(self):
        self.check('pen', (329, 196), 80, 11)

    def test_pen_cut_off(self):
        self.check('pen_cut_off', (365, 287), 92, 10)

    def test_pen_slanted(self):
        self.check('pen_slanted', (309, 279), 66, 10)

    def test_stick(self):
        """In this picture its readings run into those of the floor. 1.6 s before they did not."""
        self.check('stick', (307, 255), 18, 19)

    def test_screwdriver(self):
        before, after = grips('screwdriver')
        self.assertGreater(len(after.objects), len(before.objects))

    def test_goes_down_to_the_floor(self):
        """The arm can do it, with both fingers at the same height, and so low that it feels for the floor."""
        for name in ('pen', 'pen_cut_off', 'pen_slanted', 'stick'):
            before, after = grips(name)
            plans = [planning.plan_grip(g.__dict__, INFO['servos'], (14.6, 8.4, 6.0)) for g in after.grips
                     if g.object_index == len(before.objects)]
            good = [p for p in plans if not p.problem and planning.is_level(p)]
            self.assertTrue(good, name)
            widget = types.SimpleNamespace(THIN=GripWidget.THIN)
            self.assertTrue(all(GripWidget.can_feel(widget, p) and p.target[2] < geo.FLOOR_Z + 9 for p in good), name)


class NotFound(unittest.TestCase):
    def test_floor(self):
        """Grain, joints, shadows, the reflection of a lamp, and a round patch without readings in the middle."""
        before, after = grips('floor')
        self.assertEqual(len(after.objects), len(before.objects))

    def test_colored_pattern(self):
        rgb, depth = scene('floor')
        rgb[150:180, 380:470] = (150, 60, 30)
        before, after = grips('', rgb, depth)
        self.assertEqual(len(after.objects), len(before.objects))
        depth[150:180, 380:470] = 0                  # the same without readings is a thing
        before, after = grips('', rgb, depth)
        self.assertEqual(len(after.objects), len(before.objects) + 1)

    def test_what_is_found_by_height_stays(self):
        before, after = grips('stick_found_by_height')
        self.assertEqual([g.center for g in after.grips], [g.center for g in before.grips])


class AtThePlace(unittest.TestCase):
    """What the tidying does when the grip search finds nothing where the object should lie."""

    def run_it(self, pictures):
        """pictures: (labels, depth) of one image after the other. Returns (images taken, gripped, marks taken out)."""
        taken, gripped, forgotten = [], [], []
        with tempfile.TemporaryDirectory() as folder:
            def find_grips():
                labels, depth = pictures[len(taken)]
                taken.append(1)
                cv2.imwrite(os.path.join(folder, 'labels.png'), labels)
                cv2.imwrite(os.path.join(folder, 'depth.png'), depth)
                grip.plans = [types.SimpleNamespace(grip={'object_index': 0, 'depth': 229.0}, problem='', top=(200.0, 0.0, 0.0))] * bool(labels.any())
            grip = types.SimpleNamespace(find_grips=find_grips, plans=[], empty_reason='', drive_closer=None, go_imaging=lambda: None,
                                         arm_waits_near_imaging=lambda: True, image_pulses=INFO['servos'], scene={'folder': folder, 'fx': K[0, 0]},
                                         select=types.SimpleNamespace(value=None), grip=lambda: gripped.append(1))
            place = tuple(geo.camera_to_base((0.0, 0.0, 229.0), INFO['servos']))
            chain = types.SimpleNamespace(grip=grip, seen_at=None, steps=4, stands_still=lambda: True, place_of=lambda thing: place, wrong=[], note='',
                                          click=types.SimpleNamespace(K=K), store=types.SimpleNamespace(forget_marker=forgotten.append))
            try:
                ic.IntoClosest.grip_the_right_way(chain, [types.SimpleNamespace(id=7)])
            except (ic.ArmRefused, ic.Refused):
                pass
        return len(taken), len(gripped), forgotten

    def setUp(self):
        self.nothing, self.seen = np.zeros((400, 640), np.uint16), np.full((400, 640), 229, np.uint16)
        u, v = (int(round(x)) for x in geo.project(tuple(geo.camera_to_base((0.0, 0.0, 229.0), INFO['servos'])), INFO['servos'], K))
        self.thing, self.missing = self.nothing.copy(), self.seen.copy()
        self.thing[v - 10:v + 10, u - 30:u + 30] = 1
        self.missing[max(0, v - 80):v + 80, u - 80:u + 80] = 0

    def test_there(self):
        self.assertEqual(self.run_it([(self.thing, self.seen)]), (1, 1, []))

    def test_floor_there(self):
        self.assertEqual(self.run_it([(self.nothing, self.seen)]), (1, 0, [7]))

    def test_no_readings_takes_one_more_image(self):
        self.assertEqual(self.run_it([(self.nothing, self.missing), (self.thing, self.seen)]), (2, 1, []))
        self.assertEqual(self.run_it([(self.nothing, self.missing), (self.nothing, self.missing)]), (2, 0, [7]))


if __name__ == '__main__':
    unittest.main()
