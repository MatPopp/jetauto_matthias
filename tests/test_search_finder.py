"""Floor fit and finder of the search mode: simulated and saved scenes. No ROS and nothing moves."""
import json
import os
import unittest

import cv2
import numpy as np

from helpers import IMAGING, K, render_solids
from jetauto_panel.grip.suggestion import load_scene
from jetauto_panel.search.finder import CONTAINER, OBJECT, describe, find_things, junk
from jetauto_panel.search.floor import FAR, NoFloor, View

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data')
LOOKING = (500, 428, 331, 262, 500)              # as in the saved scenes


def walls(x0, x1, y0, y1, height, thick=4):
    """An open box: four walls."""
    return [(x0, x0 + thick, y0, y1, height), (x1 - thick, x1, y0, y1, height),
            (x0, x1, y0, y0 + thick, height), (x0, x1, y1 - thick, y1, height)]


def noted(solids, pulses=LOOKING, seen_with=None):
    depth = np.round(render_solids(seen_with or pulses, solids))
    return [f for f in find_things(View(depth, K, pulses)) if f.kind]


def load_view(folder):
    _, depth, camera = load_scene(folder)
    with open(os.path.join(folder, 'servos.json')) as f:
        servos = json.load(f)
    return View(depth.astype(float), camera, [servos[str(i)] for i in range(1, 6)])


def scenes():
    for name in sorted(os.listdir(DATA)):
        path = os.path.join(DATA, name, 'truth.json')
        if os.path.exists(path):
            with open(path) as f:
                yield name, load_view(os.path.join(DATA, name)), json.load(f)['things']


class Floor(unittest.TestCase):
    def test_empty_floor(self):
        self.assertEqual(noted([]), [])

    def test_the_arm_stands_a_bit_differently_than_the_servos_say(self):
        seen_with = (LOOKING[0], LOOKING[1] + 5, *LOOKING[2:])          # 1.2 degrees
        depth = np.round(render_solids(seen_with, []))
        view = View(depth, K, LOOKING)
        self.assertLess(np.nanpercentile(np.abs(view.height), 99), 3)

    def test_positions_with_a_tilted_camera(self):
        """The arm sags by 5 degrees more than the servos say: a block is still found at its place."""
        seen_with = (LOOKING[0], LOOKING[1], LOOKING[2], LOOKING[3] - 21, LOOKING[4])
        find, = noted([(1000, 1030, -15, 15, 30)], seen_with=seen_with)
        self.assertLess(np.hypot(find.center[0] - 1015, find.center[1]), 25)

    def test_no_floor(self):
        with self.assertRaises(NoFloor):
            View(np.zeros((400, 640)), K, LOOKING)


class Simulated(unittest.TestCase):
    def test_a_small_block_is_an_object(self):
        found = noted([(700, 730, -15, 15, 30)])
        self.assertEqual([f.kind for f in found], [OBJECT])
        self.assertLess(np.hypot(found[0].center[0] - 715, found[0].center[1]), 15)
        self.assertAlmostEqual(found[0].height, 30, delta=4)

    def test_an_open_box_is_a_container(self):
        found = noted(walls(900, 1150, -150, 150, 150))
        self.assertEqual([f.kind for f in found], [CONTAINER])
        self.assertAlmostEqual(found[0].size[0], 300, delta=30)

    def test_a_closed_box_is_not_noted(self):
        self.assertEqual(noted([(900, 1150, -150, 150, 150)]), [])

    def test_a_box_as_high_as_the_camera_is_not_noted(self):
        self.assertEqual(noted(walls(900, 1150, -150, 150, 400)), [])


class Junk(unittest.TestCase):
    def test_flecks_and_wrong_depth_readings(self):
        self.assertEqual([junk(long, height) for long, height in ((9, 5), (10, 5), (40, -60), (40, -10))],
                         ['too small', '', 'below the floor', ''])

    def test_below_the_floor_is_not_noted(self):
        depth = np.round(render_solids(LOOKING, []))
        view = View(depth, K, LOOKING)
        mask = np.zeros(depth.shape, bool)
        mask[195:210, 310:330] = True
        self.assertEqual(describe(mask, view, in_color=True).kind, OBJECT)
        view.height[mask] = -60.0
        find = describe(mask, view, in_color=True)
        self.assertEqual((find.kind, find.why), (None, 'below the floor'))


class SavedScenes(unittest.TestCase):
    """With the outlines drawn by hand: is every thing taken for what it is?"""

    def test_no_real_thing_is_junk(self):
        count = 0
        for name, view, things in scenes():
            for thing in things:
                if thing['kind'] == 'ignore':
                    continue
                mask = np.zeros(view.depth.shape, np.uint8)
                cv2.fillPoly(mask, [np.array(thing['outline'])], 1)
                find = describe(mask > 0, view, in_color=True, loose=True)
                count += 1
                self.assertNotIn(find.why, ('too small', 'below the floor'), f'{name}: {thing["name"]}')
        self.assertGreater(count, 15)

    def test_open_or_closed(self):
        count = 0
        for name, view, things in scenes():
            for thing in things:
                if thing['kind'] != CONTAINER or (thing['open'] and thing.get('cut_off')):
                    continue
                mask = np.zeros(view.depth.shape, np.uint8)
                cv2.fillPoly(mask, [np.array(thing['outline'])], 1)
                find = describe(mask > 0, view, in_color=True, loose=True)
                if find.distance < FAR:
                    count += 1
                    self.assertEqual(find.kind == CONTAINER, thing['open'], f'{name}: {thing["name"]} {find.why}')
        self.assertGreater(count, 15)


if __name__ == '__main__':
    unittest.main()
