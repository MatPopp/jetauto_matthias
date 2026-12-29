"""What went wrong on the robot on 2026-12-29 while it tidied up (data/tidy_2026_12_29): the depth images, the map and its entries of
these moments. No ROS runs and nothing moves."""
import base64
import json
import math
import os
import types
import unittest
import zlib
from dataclasses import replace

import cv2
import numpy as np

from jetauto_panel.grip.container import NoRim, find_rim
from jetauto_panel.navigation import into_closest as ic
from jetauto_panel.navigation.annotations import CONTAINER, OBJECT, AnnotationStore
from jetauto_panel.search.finder import find_things
from jetauto_panel.search.floor import View
from jetauto_panel.search.memory import SEEN, Memory, Sighting
from test_search_finder import DATA

FOLDER = os.path.join(DATA, 'tidy_2026_12_29')
with open(os.path.join(FOLDER, 'moments.json')) as f:
    SAVED = json.load(f)
K = np.array(SAVED['camera']).reshape(3, 3)
GREY, CARDBOARD = (0.78, 0.62), (0.93, 0.05)


class Moment:
    def __init__(self, name):
        self.name, saved = name, SAVED['moments'][name]
        self.robot, self.servos = tuple(saved['robot']), np.array(saved['servos'], float)
        store = AnnotationStore()
        store.set_detections('search', saved['things'])
        self.markers = list(store.markers.values())
        m = SAVED['map']
        cells = np.frombuffer(zlib.decompress(base64.b64decode(m['cells'])), np.int8)
        position = types.SimpleNamespace(x=m['origin'][0], y=m['origin'][1])
        self.room = ic.Room(types.SimpleNamespace(data=cells.tolist(), info=types.SimpleNamespace(
            width=m['width'], height=m['height'], resolution=m['resolution'], origin=types.SimpleNamespace(position=position))))

    def depth(self):
        return cv2.imread(os.path.join(FOLDER, f'{self.name}_depth.png'), cv2.IMREAD_UNCHANGED).astype(float)

    def near(self, place, kind=CONTAINER):
        return min((m for m in self.markers if m.kind == kind), key=lambda m: math.dist((m.x, m.y), place))

    def chain(self):
        """The part of the chain that finds the rim, with this image."""
        chain = ic.IntoClosest.__new__(ic.IntoClosest)
        depth = np.where(self.depth() < ic.HELD_THINGS, 0, self.depth())

        def measure(x, y, with_rim=False):
            try:
                rim = find_rim(x, y, depth, K, self.servos, image_size=(640, 400))
            except NoRim as e:
                rim = e
            return types.SimpleNamespace(rim=rim), False
        chain.click = types.SimpleNamespace(K=K, measure=measure, camera=types.SimpleNamespace(image_width=640, image_height=400))
        chain.grip = types.SimpleNamespace(mover=types.SimpleNamespace(read=lambda: self.servos))
        chain.robot, chain.markers = lambda: self.robot, lambda: self.markers
        return chain, depth


class Rim(unittest.TestCase):
    def test_the_rim_is_accepted_3_mm_beyond_the_old_limit_and_6_cm_higher(self):
        moment = Moment('rim_refused')
        chain, depth = moment.chain()
        x, y = chain.container_in(depth, moment.near(GREY))                 # raised Refused: "is not seen"
        self.assertTrue(200 < x < 480 and 100 < y < 330, (x, y))

    def test_not_if_another_container_is_nearer_to_it(self):
        moment = Moment('rim_refused')
        chain, depth = moment.chain()
        grey = moment.near(GREY)
        twin = replace(grey, id=99)
        s = moment.robot
        # the map says the wanted one is 45 cm further back, and there is another one just where the rim is seen
        away = 0.45 * np.array([math.cos(s[2]), math.sin(s[2])])
        wanted = replace(grey, x=grey.x + away[0], y=grey.y + away[1], outline=[tuple(np.add(p, away)) for p in grey.outline])
        moment.markers = [m for m in moment.markers if m.id != grey.id] + [twin, wanted]
        rim = chain.click.measure(320, 260)[0].rim
        front = np.asarray(chain.in_base(wanted))[1]
        self.assertFalse(chain.is_rim_of(rim, wanted, front, 1000.0))


class Gloss(unittest.TestCase):
    """A shiny spot of the floor is a hole in the depth image, and got into the map 0 mm high."""

    def test_is_not_noted(self):
        moment = Moment('gloss')
        view = View(moment.depth(), K, moment.servos)
        hole, = [f for f in find_things(view) if f.kind == OBJECT]
        self.assertLess(hole.height, 5.0)
        memory = Memory()
        for _ in range(SEEN + 2):
            memory.update([replace(hole, distance=310.0)], view, moment.robot)            # so far away it was then
        self.assertEqual(memory.noted(), [])

    def test_goes_from_an_older_map_when_it_is_seen_from_near(self):
        things = SAVED['moments']['blocked_way_2']['things']
        self.assertEqual(sum(t['height'] == 0.0 for t in things), 2)
        memory = Memory()
        memory.load(things)
        low = [e for e in memory.noted() if e.height < 0.005]
        self.assertEqual(len(low), 2)
        for entry in low:
            for _ in range(SEEN):
                entry.add(replace(entry.recent[-1], real=False, close=True))
        self.assertTrue(all(e.height >= 0.005 for e in memory.noted()))
        self.assertTrue(any(abs(e.height - 0.021) < 0.002 for e in memory.noted()))        # the wooden thing stays


class GreenCube(unittest.TestCase):
    """46 mm beside the best place it was gripped from there, and the fingers missed it."""

    def test_the_camera_sees_where_it_is(self):
        with open(os.path.join(FOLDER, 'green_cube.json')) as f:
            servos = np.array(json.load(f)['servos'], float)
        depth = cv2.imread(os.path.join(FOLDER, 'green_cube_depth.png'), cv2.IMREAD_UNCHANGED)
        for beside in ((0, 0), (40, -40), (-30, 50)):              # wherever the map has it
            place = ic.seen_near(depth, K, servos, np.add((210, 58), beside))
            self.assertLess(math.dist(place, (210, 58)), 5)
        self.assertGreater(math.dist(place, np.multiply(ic.GOAL, 1000)), ic.GRIP_BESIDE)          # so it moves over it first
        self.assertIsNone(ic.seen_near(depth, K, servos, (210, -80)))


class Ways(unittest.TestCase):
    def before_the_box(self, name):
        moment = Moment(name)
        box = moment.near(CARDBOARD)
        held = moment.near((0.47, 0.0), OBJECT) if name == 'blocked_way_2' else None        # just gripped: not in the map any more
        others = [m for m in moment.markers if m not in (box, held) and m.height >= 0.005]        # as they are noted now
        place = ic.place_before_box(moment.room, moment.robot, box, others)
        return math.dist(place[:2], moment.robot[:2])

    def test_straight_to_the_container_not_to_its_other_side(self):
        self.assertLess(self.before_the_box('blocked_way_2'), 0.25)            # was 0.96 m
        self.assertLess(self.before_the_box('blocked_way_3'), 0.25)            # was 0.81 m

    def test_gets_away_from_the_cube_before_nav2_drives(self):
        moment = Moment('red_cube_beside')
        cube = moment.near((0.12, 0.12), OBJECT)
        self.assertTrue(ic.beside(moment.robot, cube))                      # so Nav2 was not told, and pushed it 1 m away
        others = [m for m in moment.markers if m.height >= 0.005]
        out = ic.way_out(moment.room, moment.robot, (1.03, -0.77), others)                  # there it drove
        self.assertIsNotNone(out)
        self.assertFalse(any(ic.beside(out, m) for m in others))
        self.assertLess(math.dist(out, moment.robot[:2]), 0.25)


class Marks(unittest.TestCase):
    """The marks of two boxes were from an earlier day and far too large: 58 x 38 cm for one of 33 x 27, since the other box had stood
    there. Here are the 12 views of the recording, with the place of the robot as it was known then, and what the lidar saw."""

    @classmethod
    def setUpClass(cls):
        with open(os.path.join(FOLDER, 'containers.json')) as f:
            cls.saved = json.load(f)
        cls.shots = []
        for v in cls.saved['views']:
            depth = cv2.imread(os.path.join(FOLDER, v['depth']), cv2.IMREAD_UNCHANGED).astype(float)
            view = View(np.where(depth < ic.HELD_THINGS, 0, depth), K, np.array(v['servos'], float))
            cls.shots.append((find_things(view), view, tuple(v['robot'])))

    def after(self, shots, times=2, shift=lambda i: (0.0, 0.0, 0.0)):
        memory = Memory()
        memory.load(self.saved['marks'])
        for i, (finds, view, pose) in enumerate(shots):
            for _ in range(times):
                memory.update(finds, view, tuple(np.add(pose, shift(i))))
        boxes = [e for e in memory.noted() if e.kind == CONTAINER and e.height > 0.1]
        return [min(boxes, key=lambda e: math.dist(e.center, place)) for place in (CARDBOARD, GREY)]

    def check_sizes(self, cardboard, grey):
        self.assertAlmostEqual(cardboard.size[0], 0.33, delta=0.03)                 # 0.58
        self.assertAlmostEqual(cardboard.size[1], 0.27, delta=0.03)                 # 0.38
        self.assertAlmostEqual(grey.size[0], 0.50, delta=0.03)                      # 0.57
        self.assertAlmostEqual(grey.size[1], 0.33, delta=0.04)                      # 0.51

    def test_are_corrected(self):
        cardboard, grey = self.after(self.shots)
        self.check_sizes(cardboard, grey)
        outline = np.array(cardboard.outline, np.float32).reshape(-1, 1, 2)
        off = np.array([cv2.pointPolygonTest(outline, tuple(p), True) for p in self.saved['lidar']])
        off = off[np.abs(off) < 0.06]
        self.assertGreater(len(off), 100)
        self.assertLess(abs(np.median(off)), 0.015)                                 # the lidar sees its sides just there
        self.assertLess(np.percentile(np.abs(off), 90), 0.04)

    def test_the_rim_is_where_the_mark_is(self):
        _, grey = self.after(self.shots)
        moment = Moment('rim_refused')
        chain, _ = moment.chain()
        x, y = chain.click.measure(320, 260)[0].rim.point[:2]
        c, s = math.cos(moment.robot[2]), math.sin(moment.robot[2])
        rim = moment.robot[0] + (c * x - s * y) / 1000, moment.robot[1] + (s * x + c * y) / 1000
        apart = lambda outline: abs(cv2.pointPolygonTest(np.array(outline, np.float32).reshape(-1, 1, 2), rim, True))
        self.assertGreater(apart(moment.near(GREY).outline), 0.10)
        self.assertLess(apart(grey.outline), 0.04)

    def strips(self, box, **how):
        """What it saw while it stood at the rim: only a strip of it, again and again."""
        a, b, c, d = cv2.boxPoints(cv2.minAreaRect(np.array(box.outline, np.float32)))
        strip = np.array([a, b, b + 0.3 * (c - b), a + 0.3 * (d - a)])
        size = tuple(sorted(cv2.minAreaRect(strip.astype(np.float32))[1], reverse=True))
        for _ in range(12):
            box.add(Sighting(CONTAINER, strip.mean(0), strip, size, 0.23, 0.45, 0.3, not how.get('cut'), **how))

    def test_a_strip_seen_at_the_rim_does_not_shrink_it(self):
        for how in (dict(cut=('near', 'far'), to_edge=0.6), dict(to_edge=0.25)):
            cardboard, grey = self.after(self.shots)
            self.strips(grey, **how)
            self.check_sizes(cardboard, grey)

    def test_whatever_the_order(self):
        self.check_sizes(*self.after(self.shots[::-1]))

    def test_a_wrong_position_of_the_robot_does_not_make_them_larger(self):
        rng = np.random.default_rng(0)
        shifts = [(*rng.normal(0, 0.03, 2), rng.normal(0, 0.015)) for _ in self.shots]
        for box, old in zip(self.after(self.shots, shift=lambda i: shifts[i]), ((0.58, 0.384), (0.574, 0.511))):
            self.assertLess(box.size[0] * box.size[1], 0.8 * old[0] * old[1])
            self.assertGreater(box.size[1], 0.22)


if __name__ == '__main__':
    unittest.main()
