"""Memory of the search mode (search/memory.py): simulated drives and the three pictures of one arrangement. No ROS."""
import itertools
import json
import math
import os
import unittest
from dataclasses import replace

import cv2
import numpy as np

from helpers import K, render_solids
from jetauto_panel.search.finder import CONTAINER, OBJECT, Find, describe, find_things
from jetauto_panel.search.floor import View
from jetauto_panel.search.memory import EMPTY, SEEN, Entry, Memory, Sighting, to_base, to_map
from test_search_finder import DATA, LOOKING, load_view, scenes, walls


def look(memory, solids, x=0.0, y=0.0, error=(0.0, 0.0), times=1):
    """The robot stands at x, y (m), looks forward and believes to be `error` beside it. solids: mm on the map."""
    moved = [(a - x * 1000, b - x * 1000, c - y * 1000, d - y * 1000, h) for a, b, c, d, h in solids]
    view = View(np.round(render_solids(LOOKING, moved)), K, LOOKING)
    finds = find_things(view)
    for _ in range(times):
        memory.update(finds, view, (x + error[0], y + error[1], 0.0))
    return memory


def cube(x, y, side=30):
    return x - side / 2, x + side / 2, y - side / 2, y + side / 2, side


A, B, C = cube(800, 0), cube(900, 200), cube(850, -180)


class Drive(unittest.TestCase):
    def kinds(self, memory):
        return sorted(e.kind for e in memory.noted())

    def test_to_map_and_back(self):
        points = np.array([[500.0, 100.0], [900.0, -300.0]])
        pose = (1.0, -2.0, 0.7)
        np.testing.assert_allclose(to_base(to_map(points, pose), pose), points, atol=1e-6)
        np.testing.assert_allclose(to_map([[1000, 0]], (1, 2, math.pi / 2)), [[1, 3]], atol=1e-9)

    def test_noted_only_after_some_sightings(self):
        memory = look(Memory(), [A], times=SEEN - 1)
        self.assertEqual(memory.noted(), [])
        self.assertEqual(self.kinds(look(memory, [A])), [OBJECT])

    def test_the_same_things_from_elsewhere(self):
        memory = look(Memory(), [A, B, C], times=3)
        look(memory, [A, B, C], x=-0.2, y=0.1, error=(0.08, -0.05), times=3)
        self.assertEqual(self.kinds(memory), [OBJECT] * 3)
        for thing in (A, B, C):
            place = np.array([thing[0] + thing[1], thing[2] + thing[3]]) / 2000
            self.assertLess(min(np.hypot(*(e.center - place)) for e in memory.noted()), 0.03)

    def test_goes_on_with_what_is_in_the_map(self):
        before = look(Memory(), [A, B, C], times=3)
        known = [dict(id=str(e.id), kind=e.kind, x=e.center[0], y=e.center[1], outline=e.outline.tolist(), size=list(e.size),
                      height=e.height) for e in before.noted()]
        memory = Memory()
        memory.load(known, next_id=20)
        self.assertEqual(len(memory.noted()), 3)
        look(memory, [A, B, C, cube(1000, 50)], times=3)
        self.assertEqual(sorted(e.id for e in memory.noted()), sorted([e.id for e in before.noted()] + [20]))
        look(memory, [B, C, cube(1000, 50)], times=EMPTY)
        self.assertEqual(len(memory.noted()), 3)

    def test_under_the_camera_in_the_imaging_position(self):
        """A cube 22 cm before the robot's middle was not noted, and one that was gone stayed in the map there."""
        view = load_view(os.path.join(DATA, 'near_object_scene'))
        finds = find_things(view)
        memory = Memory()
        for _ in range(SEEN):
            memory.update(finds, view, (0.0, 0.0, 0.0))
        cube_, = memory.noted()
        self.assertLess(np.hypot(*(cube_.center - [0.225, -0.006])), 0.01)
        # an entry beside the cube, where nothing is
        ghost = Entry(9, OBJECT, cube_.center + [0.0, 0.07], cube_.outline + [0.0, 0.07], cube_.size, cube_.height, seen=9)
        ghost.recent = list(cube_.recent)
        memory.entries.append(ghost)
        for _ in range(EMPTY):
            memory.update(finds, view, (0.0, 0.0, 0.0))
        self.assertEqual(memory.noted(), [cube_])

    def test_an_outline_of_the_floor_does_not_keep_a_thing(self):
        """The cube was taken away, but the network had outlined the whole floor as one unclear thing."""
        folder = os.path.join(DATA, 'taken_away_scene')
        view = load_view(folder)
        with open(os.path.join(folder, 'pose.json')) as f:
            pose = json.load(f)['map']
        pose = pose['x'], pose['y'], pose['yaw']
        center = np.array([0.509, 0.040])
        outline = center + 0.014 * np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
        whole = Find(None, view.valid, (407.0, 24.0), [], (618.0, 440.0), 1.0, 408.0, why='unclear', label='courtyard')

        def left(find):
            memory = Memory()
            entry = Entry(9, OBJECT, center, outline, (0.028, 0.027), 0.032, seen=9)
            entry.recent = [Sighting(OBJECT, center, outline, (0.028, 0.027), 0.032, 0.3, 0.0, True)]
            memory.entries = [entry]
            for _ in range(EMPTY):
                memory.update([find], view, pose)
            return len(memory.noted())
        self.assertEqual(left(whole), 0)
        view.height[view.valid] += 12.0                         # but something low and unclear that does lie there
        self.assertEqual(left(whole), 1)

    def test_flat_marks_near_the_robot_are_not_noted(self):
        view = load_view(os.path.join(DATA, 'near_object_scene'))
        mark, = [f for f in find_things(view) if f.kind == OBJECT]
        memory = Memory()
        for _ in range(SEEN):
            memory.update([replace(mark, height=1.0)], view, (0.0, 0.0, 0.0))
        self.assertEqual(memory.noted(), [])

    def test_junk_of_an_older_map_is_dropped(self):
        def item(number, long, height):
            return dict(id=str(number), kind=OBJECT, x=number, y=0.0, outline=[[number, 0], [number, 0.01], [number + 0.01, 0]],
                        size=[long, 0.005], height=height)
        memory = Memory()
        memory.load([item(1, 0.009, 0.005), item(2, 0.03, -0.06), item(3, 0.03, 0.01)], next_id=9)
        self.assertEqual([e.id for e in memory.entries], [3])
        self.assertEqual(memory.next_id, 9)

    def test_one_bad_view_does_not_change_what_is_in_the_map(self):
        memory = Memory()
        memory.load([dict(id='8', kind=CONTAINER, x=0.7, y=0.0, outline=[[0.5, -0.2], [0.9, -0.2], [0.9, 0.2], [0.5, 0.2]],
                          size=[0.4, 0.4], height=0.231)])
        entry, = memory.entries
        entry.add(replace(entry.recent[0], height=0.111))           # seen: it was noted with 17 cm then
        self.assertAlmostEqual(entry.height, 0.231)
        for _ in range(4):
            entry.add(replace(entry.recent[0], height=0.2))         # but it can be corrected
        self.assertAlmostEqual(entry.height, 0.2)

    def test_two_things_side_by_side_stay_two(self):
        self.assertEqual(self.kinds(look(Memory(), [cube(800, 0), cube(800, 70)], times=6)), [OBJECT] * 2)

    def test_a_thing_that_was_taken_away_is_forgotten(self):
        memory = look(Memory(), [A, B], times=4)
        look(memory, [B], times=EMPTY - 1)
        self.assertEqual(len(memory.noted()), 2)
        look(memory, [B])
        self.assertEqual(len(memory.noted()), 1)
        self.assertLess(np.hypot(*(memory.noted()[0].center - [0.9, 0.2])), 0.03)

    def test_a_moved_thing_is_not_there_twice(self):
        memory = look(Memory(), [A, B], times=4)
        look(memory, [cube(1000, -200), B], times=EMPTY)
        self.assertEqual(len(memory.noted()), 2)

    def test_hidden_or_out_of_view_is_not_gone(self):
        memory = look(Memory(), [A, B], times=4)
        look(memory, [(600, 700, -100, 100, 150), B], times=3 * EMPTY)              # a box in front of A
        self.assertEqual(sum(e.kind == OBJECT for e in memory.noted()), 2)
        look(memory, [], x=2.0, times=3 * EMPTY)                                     # both are behind the robot
        self.assertEqual(sum(e.kind == OBJECT for e in memory.noted()), 2)

    def test_a_thing_put_into_a_container_is_not_noted(self):
        box = walls(700, 950, -150, 150, 60)
        memory = look(Memory(), box, times=4)
        self.assertEqual(self.kinds(memory), [CONTAINER])
        look(memory, box + [cube(850, 0)], times=6)
        self.assertEqual(self.kinds(memory), [CONTAINER])

    def test_outline_of_a_container(self):
        memory = look(Memory(), walls(900, 1150, -150, 150, 150), times=4)
        look(memory, walls(900, 1150, -150, 150, 150), x=-0.2, y=0.15, times=4)
        entry, = memory.noted()
        self.assertAlmostEqual(entry.size[0], 0.30, delta=0.04)
        self.assertAlmostEqual(entry.size[1], 0.25, delta=0.04)

    def test_a_container_that_was_moved_does_not_grow(self):
        memory = look(Memory(), walls(900, 1150, -150, 150, 150), times=9)
        look(memory, walls(1000, 1250, -50, 250, 150), times=7)                     # 10 cm back and 10 cm to the left
        entry, = memory.noted()
        self.assertLess(math.dist(entry.center, (1.125, 0.10)), 0.03)
        self.assertAlmostEqual(entry.size[0], 0.30, delta=0.04)
        self.assertAlmostEqual(entry.size[1], 0.25, delta=0.04)

    def test_a_round_container_stays_round(self):
        around = np.linspace(0, 2 * math.pi, 24, endpoint=False)
        entry = None
        rng = np.random.default_rng(1)
        for i in range(20):
            at = np.array([1.0, 0.2]) + rng.normal(0, 0.015, 2)
            s = Sighting(CONTAINER, at, at + 0.12 * np.stack([np.cos(around), np.sin(around)], 1), (0.24, 0.24), 0.1, 0.8, 0.3 * i, True)
            entry = entry or Entry(1, CONTAINER, s.center, s.outline, s.size, s.height)
            entry.add(s)
        area = cv2.contourArea(entry.outline.astype(np.float32))
        self.assertAlmostEqual(area, math.pi * 0.12 ** 2, delta=0.004)
        self.assertLess(math.dist(entry.center, (1.0, 0.2)), 0.015)

    def test_views_that_are_cut_off_say_only_what_they_show(self):
        def seen(x0, x1, cut):
            outline = np.array([(x0, -0.1), (x1, -0.1), (x1, 0.1), (x0, 0.1)])
            return Sighting(CONTAINER, outline.mean(0), outline, (x1 - x0, 0.2), 0.1, 0.7, -math.pi / 2, not cut, cut)
        entry = Entry(1, CONTAINER, np.zeros(2), seen(0, 1, ()).outline, (0.5, 0.2), 0.1)
        for _ in range(4):
            entry.add(seen(0.0, 0.3, ('right',)))           # it looks along +y: +x is on the right
        for _ in range(4):
            entry.add(seen(0.2, 0.5, ('left',)))
        self.assertAlmostEqual(entry.size[0], 0.5, delta=0.01)
        self.assertAlmostEqual(entry.center[0], 0.25, delta=0.01)

    def test_a_new_map(self):
        memory = look(Memory(), [A], times=4)
        memory.clear()
        self.assertEqual(memory.noted(), [])


class ThreeViews(unittest.TestCase):
    """One arrangement from three places. The robot's own position was up to 9 cm off."""
    @classmethod
    def setUpClass(cls):
        cls.shots = []
        for name, view, things in scenes():
            if not name.startswith('views_'):
                continue
            with open(os.path.join(os.path.dirname(__file__) or '.', '..', 'data', name, 'pose.json')) as f:
                pose = json.load(f)['odom']
            finds = []
            for thing in things:
                if thing['kind'] != 'ignore' and not thing.get('hidden_partly'):
                    mask = np.zeros(view.depth.shape, np.uint8)
                    cv2.fillPoly(mask, [np.array(thing['outline'])], 1)
                    finds.append(describe(mask > 0, view, in_color=True, loose=True))
            cls.shots.append((finds, view, (pose['x'], pose['y'], pose['yaw'])))

    def test_every_thing_once_in_any_order(self):
        self.assertEqual(len(self.shots), 3)
        for order in itertools.permutations(self.shots):
            memory = Memory()
            for finds, view, pose in order:
                for _ in range(SEEN):
                    memory.update(finds, view, pose)
            kinds = [e.kind for e in memory.noted()]
            # fish, remote control, screwdriver, blue and green cube, tube; bowl and tall box. The organiser is always cut off
            self.assertEqual((kinds.count(OBJECT), kinds.count(CONTAINER)), (6, 2))


class RemovedBox(unittest.TestCase):
    """Live, 2026-12-28: a box was taken away, but stayed in the map, because the network outlined the floor as a thing."""
    def test_it_is_forgotten(self):
        folder = os.path.join(DATA, 'removed_box_scene')
        view = load_view(folder)
        with open(os.path.join(folder, 'removed.json')) as f:
            box = json.load(f)
        with open(os.path.join(folder, 'pose.json')) as f:
            pose = json.load(f)['map']
        center, outline = np.array([box['x'], box['y']]), np.array(box['outline'])
        entry = Entry(1, CONTAINER, center, outline, tuple(box['size']), box['height'], seen=9)
        entry.recent = [Sighting(CONTAINER, center, outline, tuple(box['size']), box['height'], 1.1, 0.0, True)]
        floor = Find(None, view.valid & (np.abs(np.nan_to_num(view.height)) < 10), (2000.0, 0.0), [], (2885.0, 2014.0), 6.0,
                     2047.0, why='too far away', label='courtyard')
        memory = Memory()
        memory.entries = [entry]
        for _ in range(EMPTY):
            self.assertEqual(len(memory.noted()), 1)
            memory.update([floor], view, (pose['x'], pose['y'], pose['yaw']))
        self.assertEqual(memory.noted(), [])


if __name__ == '__main__':
    unittest.main()
