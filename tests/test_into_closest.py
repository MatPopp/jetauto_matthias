""""Put into closest container" (navigation/into_closest.py): the chain with a simulated robot, and finding the things again in
rendered and saved depth images. No ROS runs and nothing moves."""
import dataclasses
import json
import math
import os
import threading
import time
import types
import unittest
from unittest import mock

import cv2
import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.grip import grip_object as go
from jetauto_panel.grip.container import NoRim, Rim, find_rim
from jetauto_panel.navigation.annotations import CONTAINER, OBJECT, AnnotationStore
from jetauto_panel.navigation.map_files import Refused
from jetauto_panel.navigation import into_closest as ic
from jetauto_panel.search.finder import find_things
from jetauto_panel.tracking import menu

from helpers import IMAGING, K, render_solids
from test_search_finder import DATA, scenes, walls


def room(blocked=(), size=(100, 100), low=(-1.0, -2.5)):
    """Map with 5 cm cells, everything free but the blocked rectangles (x0, x1, y0, y1)."""
    cells = np.zeros((size[1], size[0]), np.int8)
    for x0, x1, y0, y1 in blocked:
        i = [int(round((v - o) / 0.05)) for v, o in ((x0, low[0]), (x1, low[0]), (y0, low[1]), (y1, low[1]))]
        cells[i[2]:i[3], i[0]:i[1]] = 100
    position = types.SimpleNamespace(x=low[0], y=low[1])
    return types.SimpleNamespace(data=cells.ravel().tolist(), info=types.SimpleNamespace(
        width=size[0], height=size[1], resolution=0.05, origin=types.SimpleNamespace(position=position)))


def square(x, y, long, wide=None):
    a, b = long / 2, (wide or long) / 2
    return [[x - a, y - b], [x + a, y - b], [x + a, y + b], [x - a, y + b]]


def marker(number, kind, x, y, side=0.04, height=0.03):
    return dict(id=number, kind=kind, x=x, y=y, outline=square(x, y, side), height=height, size=[side, side])


class Places(unittest.TestCase):
    def setUp(self):
        self.store = AnnotationStore()

    def add(self, *items):
        self.store.set_detections('search', items)
        return list(self.store.markers.values())

    def test_closest_container(self):
        thing, near, far = self.add(marker(1, OBJECT, 0, 0), marker(2, CONTAINER, 1, 0), marker(3, CONTAINER, 0, -3))
        self.assertEqual(ic.containers_near([thing, far, near], thing), [near, far])
        self.assertEqual(ic.containers_near([thing], thing), [])

    def test_closest_by_its_edge(self):
        thing, large, small = self.add(marker(1, OBJECT, 0, 0), marker(2, CONTAINER, 1.0, 0, side=1.0),
                                       marker(3, CONTAINER, 0, -0.9, side=0.2))
        self.assertEqual(ic.containers_near([thing, small, large], thing), [large, small])

    def test_the_camera_is_far_enough_from_a_high_container(self):
        for distance in (*ic.DISTANCES, ic.STAND[CONTAINER][1]):
            for high in (45, 130, 232):
                point = np.array([1000 * distance, 0.0, geo.FLOOR_Z + max(0, high - ic.LOWER)])
                q, error = geo.look_at(point, K, ic.LOOKING)
                camera = geo.camera_pose(np.array([*q, 500.0]))[:3, 3]
                self.assertLess(error, 5)
                self.assertGreater(np.linalg.norm(point - camera), 200)
                self.assertGreater(camera[2] - geo.FLOOR_Z, high + 40)                  # sees the inside, too

    def test_stands_on_the_near_side_facing_it(self):
        thing, = self.add(marker(1, OBJECT, 2.0, 0.0))
        x, y, yaw = ic.place_to_stand(ic.Room(room()), (0, 0, 0), thing, [])
        self.assertAlmostEqual(x, 2.0 - ic.GRIPS_AT + ic.NEARER, delta=0.01)     # where it can grip at once, it is flat
        high, = self.add(marker(2, OBJECT, 2.0, 0.0, height=0.05))
        self.assertAlmostEqual(ic.place_to_stand(ic.Room(room()), (0, 0, 0), high, [])[0], 2.0 - ic.GRIPS_AT, delta=0.01)
        self.assertAlmostEqual(y, 0.0, delta=0.01)
        self.assertAlmostEqual(yaw, 0.0, delta=0.01)

    def test_not_into_a_wall_and_not_through_one(self):
        thing, = self.add(marker(1, OBJECT, 2.0, 0.0))
        for blocked in ((1.2, 1.7, -0.4, 0.4), (1.7, 1.75, -0.6, 0.6)):
            x, y, _ = ic.place_to_stand(ic.Room(room([blocked])), (0, 0, 0), thing, [])
            self.assertFalse(blocked[0] - 0.14 < x < blocked[1] + 0.14 and blocked[2] - 0.14 < y < blocked[3] + 0.14)
            self.assertTrue(ic.Room(room([blocked])).clear((x, y), (2.0, 0.0)))
        everywhere = ic.Room(room([(1.0, 3.0, -1.0, 1.0)]))
        self.assertIsNone(ic.place_to_stand(everywhere, (0, 0, 0), thing, []))

    def test_not_on_another_thing(self):
        thing, other = self.add(marker(1, OBJECT, 2.0, 0.0), marker(2, OBJECT, 1.8, 0.0))
        x, y, _ = ic.place_to_stand(ic.Room(room()), (0, 0, 0), thing, [other])
        self.assertGreater(math.hypot(x - 1.8, y), ic.PASS)

    def test_never_where_the_way_leads_over_something(self):
        thing, other = self.add(marker(1, OBJECT, 2.0, 0.0), marker(2, OBJECT, 0.9, 0.0))
        place = ic.place_to_stand(ic.Room(room()), (0, 0, 0), thing, [other])
        self.assertGreater(math.dist(place[:2], (0.9, 0.0)), ic.PASS)
        self.assertFalse(ic.over([(0, 0), place[:2]], thing))
        # a row of things from wall to wall
        row = self.add(marker(1, OBJECT, 2.0, 0.0), *(marker(n + 2, OBJECT, 0.9, -2.4 + 0.2 * n) for n in range(25)))
        self.assertIsNone(ic.place_to_stand(ic.Room(room()), (0, 0, 0), row[0], row[1:]))

    def test_goes_around_a_thing_on_the_way(self):
        thing, other = self.add(marker(1, OBJECT, 2.0, 0.0), marker(2, OBJECT, 0.9, 0.0))
        way = ic.Ways(ic.Room(room()), (0, 0, 0), [other]).to((1.8, 0.0))
        self.assertFalse(ic.over(way, other))

    def test_away_from_an_object_it_stands_on(self):
        thing, = self.add(marker(1, OBJECT, 0.1, 0.0))
        self.assertIsNotNone(ic.place_to_stand(ic.Room(room()), (0, 0, 0), thing, []))

    def test_only_turns_if_it_is_near_enough(self):
        thing, = self.add(marker(1, OBJECT, 0.25, 0.0))
        x, y, yaw = ic.place_to_stand(ic.Room(room()), (0, 0, math.pi / 2), thing, [])
        self.assertLess(math.hypot(x, y), 0.05)
        self.assertAlmostEqual(yaw, 0.0, delta=0.01)

    def test_things_close_together(self):
        # the robot's middle stops 22 cm before the object, with the other one 10 cm beside it
        thing, beside, behind = self.add(marker(1, OBJECT, 2.0, 0.0), marker(2, OBJECT, 2.0, 0.1), marker(3, OBJECT, 2.1, 0.0))
        self.assertIsNotNone(ic.place_to_stand(ic.Room(room()), (0, 0, 0), thing, [beside, behind]))

    def test_the_way_around_a_wall(self):
        ways = ic.Ways(ic.Room(room([(1.0, 1.1, -2.5, 1.0)])), (0, 0, 0))
        way = ways.to((2.0, 0.0))
        length = np.linalg.norm(np.diff(way, axis=0), axis=1)
        self.assertLess(length.max(), 0.1)
        self.assertTrue(2.9 < length.sum() < 3.6, length.sum())
        self.assertGreater(way[:, 1].max(), 1.1)
        self.assertAlmostEqual(np.linalg.norm(np.diff(ways.to((0.5, 0.5)), axis=0), axis=1).sum(), 0.707, delta=0.02)
        closed = ic.Ways(ic.Room(room([(1.0, 1.1, -2.5, 2.5)])), (0, 0, 0))
        self.assertIsNone(closed.to((2.0, 0.0)))

    def test_a_large_map_is_quick(self):
        begin = time.monotonic()
        ic.Ways(ic.Room(room(size=(400, 400), low=(-10.0, -10.0))), (0, 0, 0)).to((9.0, 9.0))
        self.assertLess(time.monotonic() - begin, 1.0)

    def test_square_to_the_container(self):
        box, = self.add(marker(1, CONTAINER, 2.0, 0.0, side=0.3, height=0.1))
        for robot in ((0, 0.4, 0), (0, -0.4, 0)):
            _, _, yaw = ic.place_to_stand(ic.Room(room()), robot, box, [])
            self.assertAlmostEqual(yaw, 0.0, delta=0.2)

    def test_no_detour_to_the_container(self):
        box, = self.add(marker(1, CONTAINER, 0.7, 0.0, side=0.3, height=0.2))       # its edge is 55 cm away
        for yaw in (0.0, math.pi, 1.5):
            x, y, turned = ic.place_to_stand(ic.Room(room()), (0, 0, yaw), box, [])
            self.assertLess(math.hypot(x, y), 0.12)
            self.assertAlmostEqual(turned, 0.0, delta=0.2)
        # nor more than needed from right before it, and near enough for a rim that counts at once
        x, y, _ = ic.place_to_stand(ic.Room(room()), (0.3, 0, 0), box, [])
        self.assertLess(math.hypot(x - 0.3, y), 0.25)
        self.assertLess(max(ic.DISTANCES), 0.7)

    def test_the_last_bit_to_a_container_is_free(self):
        # a bowl with a large box beside it: the box reaches into the way of the robot, not of its middle
        bowl, box = self.add(marker(1, CONTAINER, 0.8, 0.0, side=0.2, height=0.05), marker(2, CONTAINER, 0.6, 0.41, side=0.6, height=0.23))
        seen = ic.Room(room([(0.3, 0.9, 0.1, 0.7)]))                    # the lidar sees the box
        robot = 0.1, 0.0, 0.0
        self.assertTrue(ic.in_front(ic.Room(room()), robot, bowl, []))
        self.assertFalse(ic.in_front(ic.Room(room()), robot, bowl, [box]))
        self.assertFalse(ic.in_front(seen, robot, bowl, []))
        x, y, _ = ic.place_to_stand(seen, robot, bowl, [box])           # from another side
        self.assertTrue(ic.last_bit_free(seen, (x, y), bowl, [box]))
        self.assertLess(y, -0.05)
        # the large box itself is no obstacle on the way to it
        self.assertTrue(ic.in_front(seen, (0.6, -0.4, math.pi / 2), box, []))

    def test_over_a_long_side(self):
        box, = self.add(marker(1, CONTAINER, 1.0, 0.0, side=1.0))       # far from its corners and its middle
        self.assertTrue(ic.over([(0.5, -0.25), (0.45, -0.25)], box))

    def test_front(self):
        box, = self.add(marker(1, CONTAINER, 2.0, 0.0, side=0.4, height=0.2))
        self.assertTrue(np.allclose(ic.front_of(box, (0, 0, 0)), (1.8, 0.0)))
        self.assertTrue(np.allclose(ic.front_of(box, (2.0, -1.0, 0)), (2.0, -0.2)))
        self.store.add_marker(CONTAINER, 1.0, 1.0)
        self.assertTrue(np.allclose(ic.front_of(list(self.store.markers.values())[-1], (0, 0, 0)), (1.0, 1.0)))

    def test_in_front(self):
        thing, = self.add(marker(1, OBJECT, 2.0, 0.0))
        free, wall = ic.Room(room()), ic.Room(room([(1.8, 1.85, -1, 1)]))
        self.assertTrue(ic.in_front(free, (1.75, 0, 0), thing))
        self.assertFalse(ic.in_front(free, (1.4, 0, 0), thing))
        self.assertFalse(ic.in_front(free, (1.75, 0, math.pi), thing))
        self.assertFalse(ic.in_front(free, (0.0, 0, 0), thing))
        self.assertFalse(ic.in_front(wall, (1.72, 0, 0), thing))

    def test_over(self):
        thing, = self.add(marker(1, OBJECT, 1.0, 0.1))
        self.assertTrue(ic.over([(0, 0), (2, 0)], thing))
        self.assertFalse(ic.over([(0, 0), (0.7, 0)], thing))
        self.assertFalse(ic.over([(0, -0.5), (2, -0.5)], thing))
        self.assertFalse(ic.over([], thing))


class World:
    """The robot, its arm and camera. Things: boxes and containers of the map, in m."""
    BOX = dict(x=2.5, y=1.0, side=0.30, height=0.10)

    def __init__(self, thing=(1.5, 0.0), really=(0.0, 0.0)):
        """really: the things are that far beside their places in the map, m."""
        self.store = AnnotationStore()
        self.store.set_detections('search', [marker(1, OBJECT, *thing), marker(2, CONTAINER, self.BOX['x'], self.BOX['y'],
                                                                               self.BOX['side'], self.BOX['height'])])
        self.store.note_map('map')
        self.thing, self.box = self.store.markers.values()
        self.really, self.at, self.pulses = really, (0.0, 0.0, 0.0), np.array(IMAGING, float)
        self.high = 100                        # mm, the container really
        self.avoided, self.driven_with, self.travelled = [], [], 0
        self.gone, self.beside, self.problem = False, [], ''
        self.put_at = []                       # where on the floor, m in the map
        self.log, self.pixels, self.result, self.on_drive = [], {}, {}, lambda pose: True
        test = self

        class Nav:
            running, pose, text, arrived, route, slow = False, None, '', False, [], 0.0

            def check(self, pose):
                pass

            def avoid(self, outlines):
                test.avoided.append(outlines)

            def place(self):
                return test.at

            def left_text(self):
                return ''

            def move(self, pose, arm=None):
                test.log.append(('drive', pose.name))
                test.driven_with.append(arm)
                if arm is not None:
                    test.travel(arm)
                self.pose, self.running, self.arrived = pose, True, False
                self.route = [test.at[:2], (pose.x, pose.y)]
                threading.Thread(target=self.drive, args=(pose,), daemon=True).start()

            def drive(self, pose):
                time.sleep(0.15 + self.slow)
                if self.running:
                    if test.on_drive(pose):
                        test.at = pose.x, pose.y, pose.yaw
                        self.arrived, self.text = True, f'Arrived at {pose.name}'
                    self.running = False

            def stop(self, reason='stopped'):
                if self.running:
                    self.running, self.text = False, f'Move to pose stopped: {reason}'
        self.nav = Nav()
        self.mover = types.SimpleNamespace(start=lambda: None, gripper=325.0, arm=self.pulses, read=lambda: self.pulses)
        self.grip = types.SimpleNamespace(
            held=None, hovering=None, busy=threading.Lock(), config={'imaging_pose': IMAGING}, mover=self.mover,
            travel=self.travel, run=self.run, halt=lambda: self.log.append('halt'),
            go_imaging=self.go_imaging, find_grips=self.find_grips, plans=[], select=types.SimpleNamespace(value=None),
            grip=self.take, is_holding=lambda: self.grip.held is not None, empty_reason='', set_down=self.set_down, status=types.SimpleNamespace(object=''),
            node=types.SimpleNamespace(get_logger=lambda: types.SimpleNamespace(info=lambda text: None)))
        class Click:
            clicks, followed = 0, []
            end_following = lambda self, clicks: self.followed.append(clicks)
            K, camera = K, types.SimpleNamespace(image_width=640, image_height=400)
            newest_depth, measure = staticmethod(self.depth), staticmethod(self.measure)
            depth_time = property(lambda _: time.monotonic())
        self.click = Click()
        self.mapping = types.SimpleNamespace(mode='2D', state='running')
        self.action = ic.IntoClosest(self.store, types.SimpleNamespace(map_msg=room()), self.nav, self.grip, self.click,
                                     self.actions, self.mapping)
        self.action.steps = 1                  # what the fakes here can do. All stages: tools/tidy_sim.py, test_in_one_go.py

    def run(self, name, action):
        if not self.grip.busy.acquire(blocking=False):
            return False

        def work():
            try:
                action()
            except Exception as e:
                self.grip.status.object = str(e)
            finally:
                self.grip.busy.release()
        threading.Thread(target=work, daemon=True).start()
        return True

    def go_imaging(self):
        self.pulses = np.array(IMAGING, float)

    def find_grips(self):
        """What is really there: the thing, and self.beside (m from the thing's place in the map)."""
        places = [(self.thing.x + dx, self.thing.y + dy) for dx, dy in [self.really] * (not self.gone) + self.beside]
        self.grip.plans = [types.SimpleNamespace(grip={'object_index': i}, top=(*ic.to_base([p], self.at)[0], -50.0),
                                                 problem=self.problem) for i, p in enumerate(places)]

    def look_up(self, grip, camera, point):
        """An image from above, 1 mm per pixel, with the point in the middle."""
        self.looked = point
        labels = np.zeros((600, 600), np.uint16)
        for i, plan in enumerate(grip.plans):
            column, row = (int(round(300 + plan.top[k] - point[k])) for k in (0, 1))
            if 10 <= row < 590 and 10 <= column < 590:
                labels[row - 10:row + 10, column - 10:column + 10] = i + 1
        return labels, (300, 300), {i: 1.0 for i in range(len(grip.plans))}

    def take(self):
        self.log.append(menu.GRIP)
        end = time.monotonic() + 0.2
        while time.monotonic() < end:
            if 'halt' in self.log:
                raise RuntimeError('stopped')
            time.sleep(0.01)
        if self.result.get(menu.GRIP):
            raise Refused(self.result[menu.GRIP])
        self.grip.held = types.SimpleNamespace(grip={})

    def set_down(self, plan):
        self.log.append(menu.PUT_NOW)
        self.put_at.append(tuple(ic.to_map([plan], self.at)[0]))
        self.grip.held = None

    def travel(self, pose, opening=None, exact=False):
        self.travelled += opening is not None
        self.pulses = self.mover.arm = np.array(pose, float)

    def depth(self):
        def there(x, y):
            dx, dy = x + self.really[0] - self.at[0], y + self.really[1] - self.at[1]
            c, s = math.cos(self.at[2]), math.sin(self.at[2])
            return 1000 * (c * dx + s * dy), 1000 * (-s * dx + c * dy)
        solids = []
        if self.grip.held is None:
            x, y = there(self.thing.x, self.thing.y)
            solids.append((x - 20, x + 20, y - 20, y + 20, 30))
        x, y = there(self.box.x, self.box.y)
        solids += walls(x - 150, x + 150, y - 150, y + 150, self.high)
        self.solids = solids
        return np.round(render_solids(self.pulses, solids)).astype(np.uint16)

    def measure(self, x, y, with_rim):
        try:
            rim = find_rim(x, y, self.depth(), K, self.pulses, image_size=(640, 400))
        except NoRim as e:
            rim = e
        return types.SimpleNamespace(rim=rim), False

    def actions(self, name, size, pixel):
        self.log.append(name)
        self.pixels[name] = pixel
        end, problem, state = time.monotonic() + 0.2, self.result.get(name), dict(aborted=False)

        def running():
            if state['aborted'] or time.monotonic() > end:
                if not problem and not state['aborted']:
                    self.grip.held = None
                return False
            return True
        return types.SimpleNamespace(running=running, text=lambda: 'at work', taken_over=lambda: False,
                                     abort=lambda: state.update(aborted=True), result=lambda: problem or 'fine')

    def go(self):
        with mock.patch.object(go, 'look_up', self.look_up), mock.patch.object(ic, 'is_hidden', lambda *a: False):
            self.action.start(self.thing)
            self.action.thread.join(20)
        return self.action.text


class Plan(tuple):
    """x, y of plan_place()."""
    problem = ''


class Chain(unittest.TestCase):
    def test_all_of_it(self):
        world = World(really=(0.03, -0.03))
        self.assertEqual(world.go(), 'done.')
        self.assertEqual(world.log, [('drive', 'the object'), menu.GRIP, ('drive', 'the container'), menu.PUT_INTO])
        self.assertEqual(list(world.store.markers), [world.box.id])
        self.assertEqual(world.store.ignored, set())             # something new may be found there
        self.assertIn('done', world.action.status())
        world.nav.pose = object()                                # a later "Move to pose"
        self.assertEqual(world.action.status(), '')

    def test_grips_what_lies_in_the_imaging_position(self):
        world = World()
        world.result[menu.GRIP] = 'too slippery'
        self.assertEqual(world.go(), 'ended: too slippery.')
        self.assertAlmostEqual(world.looked[0], 1000 * (ic.GRIPS_AT - ic.NEARER), delta=1)
        self.assertAlmostEqual(world.looked[1], 0.0, delta=1)
        self.assertIn(world.thing.id, world.store.markers)

    def test_the_object_is_not_there(self):
        world = World(really=(0.25, 0.0))
        text = world.go()
        self.assertIn('Nothing lies at the place of the object', text)
        self.assertIn('no other object lies within 15 cm', text)
        self.assertEqual(world.log, [('drive', 'the object')])
        self.assertEqual(list(world.store.markers), [world.box.id])
        self.assertEqual(world.store.ignored, set())             # something new may be found there

    def beside_it(self, *beside):
        """Nothing at the place in the map, these things beside it, and an entry for the first of them."""
        world = World()
        world.gone, world.beside = True, list(beside)
        x, y = world.thing.x + beside[0][0], world.thing.y + beside[0][1]
        items = [marker(1, OBJECT, world.thing.x, world.thing.y), marker(3, OBJECT, x + 0.02, y),
                 marker(2, CONTAINER, 2.5, 1.0, 0.30, 0.10)]
        world.store.set_detections('search', items)
        by_key = {m.key: m for m in world.store.markers.values()}
        world.thing, world.box, world.other = by_key['1'], by_key['2'], by_key['3']
        return world

    def test_nothing_there_but_one_thing_beside_it(self):
        world = self.beside_it((0.0, 0.11))
        text = world.go()
        self.assertIn('done. Nothing lies at the place', text)
        self.assertIn('used instead, 10 cm away', text)
        self.assertEqual(world.grip.select.value, 0)
        self.assertEqual(list(world.store.markers), [world.box.id])            # both entries are gone

    def test_the_thing_beside_it_stays_in_the_map_if_not_gripped(self):
        world = self.beside_it((0.0, 0.11))
        world.result[menu.GRIP] = 'too slippery'
        self.assertIn('ended: too slippery', world.go())
        self.assertEqual(set(world.store.markers), {world.box.id, world.other.id})

    def test_two_pieces_are_one_thing_but_not_two_things(self):
        self.assertIn('done.', self.beside_it((0.0, 0.10), (0.0, 0.13)).go())
        world = self.beside_it((0.0, 0.10), (0.0, -0.10))
        self.assertIn('2 other objects lie within 15 cm', world.go())
        self.assertEqual(world.log, [('drive', 'the object')])
        self.assertIn(world.other.id, world.store.markers)

    def test_the_thing_beside_it_is_out_of_reach(self):
        world = self.beside_it((0.0, 0.11))
        world.problem = 'too far'
        self.assertIn('cannot grip the object beside it', world.go())
        self.assertNotIn(menu.GRIP, world.log)

    def test_does_not_drive_if_it_stands_there_already(self):
        world = World(thing=(0.23, 0.0))
        self.assertEqual(world.go(), 'done.')
        self.assertEqual(world.log[0], menu.GRIP)

    def test_not_put_in(self):
        world = World()
        world.result[menu.PUT_INTO] = 'The rim is too high'
        self.assertEqual(world.go(), 'ended: The rim is too high. The object is still in the gripper.')

    def test_drive_fails(self):
        world = World()

        def fail(pose):
            world.nav.text = 'Move to pose stopped: Nav2 found no way there'
            return False
        world.on_drive = fail
        self.assertIn('found no way', world.go())
        self.assertEqual(world.log, [('drive', 'the object')])

    def test_a_little_short_of_the_pose_is_near_enough(self):
        world = World()

        def short(pose):
            world.at, world.nav.text = (pose.x - 0.06, pose.y, pose.yaw), 'Move to pose stopped: 6 cm short of the pose'
            return False
        world.on_drive = short
        self.assertEqual(world.go(), 'done.')

    def test_stop_while_driving_and_while_gripping(self):
        for when in ('drive', 'grip'):
            world = World(thing=(1.5, 0.0) if when == 'drive' else (0.23, 0.0))
            world.nav.slow = 2.0
            with mock.patch.object(go, 'look_up', world.look_up), mock.patch.object(ic, 'is_hidden', lambda *a: False):
                world.action.start(world.thing)
                end = time.monotonic() + 10
                while not world.log and time.monotonic() < end:
                    time.sleep(0.01)
                world.action.stop('STOP', wait=True)
            self.assertFalse(world.action.running)
            self.assertEqual(world.action.text, 'stopped (STOP).')
            self.assertEqual([e for e in world.log if e != 'halt'], world.log[:1])
            self.assertIsNone(world.grip.held)

    def test_does_not_drive_over_something(self):
        world = World()
        world.nav.slow = 1.0
        world.store.add_marker(OBJECT, 0.6, 0.6)
        move = world.nav.move

        def detour(pose, arm=None):
            move(pose, arm)
            world.nav.route = [(0, 0), (0.6, 0.6), (pose.x, pose.y)]        # as if Nav2 did not know
        world.nav.move = detour
        with mock.patch.object(ic, 'GRACE', 0.2):
            self.assertIn('leads over the object', world.go())
        self.assertFalse(world.nav.running)

    def test_no_long_detour(self):
        """Recorded: Nav2 took a gap for closed and drove off around everything, 7 instead of 1.7 m."""
        world = World()
        world.action.steps, world.nav.slow = 2, 1.5
        world.action.drive_short = lambda *a: False                # its own driver finds no way
        move = world.nav.move

        def later(pose, arm=None):
            move(pose, arm)
            threading.Timer(0.6, lambda: setattr(world.nav, 'route', [(0, 0), (0, -2.5), (3, -2.5), (pose.x, pose.y)])).start()
        world.nav.move = later
        with mock.patch.object(ic, 'GRACE', 0.2):
            self.assertIn('m longer', world.go())
        self.assertFalse(world.nav.running)

    def test_nav2_does_not_arrive_backwards(self):
        world, poses, turns = World(), [], []
        world.action.steps, world.on_drive = 2, lambda pose: poses.append(pose.yaw) or True
        world.action.drive_short = lambda name, place, *a: bool(poses) and turns.append(place)
        world.action.launch(lambda: world.action.drive('there', (-1.5, 0.0, 0.0), IMAGING, []))
        world.action.thread.join(10)
        self.assertAlmostEqual(abs(poses[0]), math.pi, delta=0.05)               # forwards, there it turns
        self.assertAlmostEqual(turns[0][2], 0.0)

    def test_shows_nav2_the_low_things(self):
        world = World()
        world.store.add_marker(OBJECT, 0.6, 0.6)
        world.store.add_marker(OBJECT, 0.05, 0.0)               # it stands on that one
        self.assertEqual(world.go(), 'done.')
        to_object, to_box, end = world.avoided
        self.assertEqual(len(to_object), 2)                     # the other one and the container
        self.assertIn([[0.6, 0.6]], to_object)
        self.assertNotIn(world.box.outline, to_box)             # nor what it carries
        self.assertNotIn(world.thing.outline, to_box)
        self.assertEqual(end, [])

    def test_drives_there_looking_at_the_rim(self):
        world = World()
        self.assertIn('done', world.go())
        first, second = world.driven_with
        self.assertEqual(list(first), list(IMAGING))            # to the object: as it will be looked at there
        self.assertEqual(world.travelled, 0)                    # no other movement before it looks for the rim
        front = world.action.in_base(world.box)[1]
        x, y = geo.project((*front, geo.FLOOR_Z + 60), [*second[:4], 500], K)
        self.assertLess(abs(x - K[0, 2]) + abs(y - K[1, 2]), 40)
        camera = geo.camera_pose(np.array([*second[:4], 500]))[:3, 3]
        self.assertGreater(math.dist(camera, (*front, geo.FLOOR_Z + 100)), 200)

    def test_looks_up_if_the_rim_is_higher_than_the_map_says(self):
        """17 cm in the map, but 23 cm: the rim was above the picture (data/rim_not_seen_scene)."""
        def noted_too_low(high=280):
            world = World()
            world.high = high
            world.store.set_detections('search', [marker(1, OBJECT, 1.5, 0.0), marker(2, CONTAINER, 2.5, 1.0, 0.30, 0.17)])
            world.thing, world.box = world.store.markers.values()
            return world
        world = noted_too_low()
        self.assertEqual(world.go(), 'done.')
        self.assertGreaterEqual(world.travelled, 1)             # it had to look higher
        world = noted_too_low(230)
        self.assertEqual(world.go(), 'done.')
        self.assertEqual(world.travelled, 0)                    # 6 cm higher is accepted if the rim is in the picture
        with mock.patch.object(ic, 'HIGHER', (0.0,)):
            self.assertIn('is not seen', noted_too_low().go())

    def test_the_rim_is_not_there_at_all(self):
        world = World(really=(0.0, 0.0))
        world.high = 1
        text = world.go()
        self.assertIn('there is only floor where the container', text)
        self.assertEqual([m for m in world.store.markers.values() if m.kind == CONTAINER], [])
        self.assertIn('still in the gripper', text)
        self.assertEqual(world.travelled, 0)                    # it does not look higher for it

    def test_no_tracking_afterwards(self):
        world = World()
        world.click.followed.clear()
        world.go()
        self.assertEqual(len(world.click.followed), 1)

    def walled(self, world, *boxes):
        world.action.source.map_msg = room(boxes)

    def test_no_container_can_be_reached(self):
        world = World()
        self.walled(world, (1.7, 1.8, 0.2, 2.5), (1.8, 4.0, 0.2, 0.3))
        self.assertIn('not gripped, because there is no free place', world.go())
        self.assertEqual(world.log, [])

    def second_box(self, world, x=1.5, y=-2.0):
        self.assertTrue(world.store.add_marker(CONTAINER, x, y) is not None)
        return [m for m in world.store.markers.values() if m.kind == CONTAINER][-1]

    def test_next_closest_container(self):
        world = World()
        second = self.second_box(world)
        self.walled(world, (1.7, 1.8, 0.2, 2.5), (1.8, 4.0, 0.2, 0.3))
        world.action.look_for = lambda marker: world.log.append(marker.id) or (320, 200)
        text = world.go()
        self.assertIn('done. The closest container could not be used', text)
        self.assertEqual(world.log, [('drive', 'the object'), menu.GRIP, ('drive', 'the container'), second.id,
                                     menu.PUT_INTO])

    def test_next_closest_container_if_the_drive_finds_no_way(self):
        world = World()
        second = self.second_box(world)
        world.action.look_for = lambda marker: world.log.append(marker.id) or (320, 200)

        def drive(pose):
            if pose.name == 'the container' and pose.y > 0:
                world.nav.text = 'Move to pose stopped: Nav2 found no way there'
                return False
            return True
        world.on_drive = drive
        self.assertIn('done. The closest', world.go())
        self.assertEqual(world.log[-2:], [second.id, menu.PUT_INTO])

    def test_a_joystick_does_not_lead_to_the_next_container(self):
        world = World()
        self.second_box(world)

        def drive(pose):
            world.nav.text = f'Move to pose stopped: {ic.JOYSTICK}'
            return pose.name == 'the object'
        world.on_drive = drive
        self.assertIn(ic.JOYSTICK, world.go())
        self.assertEqual(world.log.count(('drive', 'the container')), 1)

    def test_from_another_side(self):
        world = World()
        world.result[menu.PUT_INTO] = 'The rim is too high'
        world.go()
        self.assertEqual((world.action.outcome, world.action.box.id), (ic.NOT_PUT, world.box.id))
        first = world.action.stood
        world.result.clear()
        world.action.carry(world.thing, not_from=(world.box.id, first))
        world.action.thread.join(20)
        self.assertEqual((world.action.outcome, world.action.text), (ic.DONE, 'done.'))
        a, b = (math.atan2(p[1] - world.box.y, p[0] - world.box.x) for p in (first, world.at))
        self.assertGreaterEqual(abs(math.remainder(a - b, math.tau)), ic.OTHER_SIDE - 0.01)

    def test_no_container_left_to_try(self):
        world = World()
        world.result[menu.PUT_INTO] = 'The rim is too high'
        world.go()
        world.action.carry(world.thing, skip=(world.box.id,))
        world.action.thread.join(20)
        self.assertEqual((world.action.outcome, world.action.box), (ic.NOT_PUT, None))

    def test_on_the_floor(self):
        world = World()
        with self.assertRaises(Refused):
            world.action.set_down(1.0, -1.0)                    # nothing is held
        world.grip.held = types.SimpleNamespace(grip={}, closing_deg=0.0)
        world.grip.config['correction_mm'] = (0, 0, 0)
        with mock.patch.object(ic, 'plan_place', lambda held, xy, *a, **k: Plan(xy)):
            world.action.set_down(1.0, -1.0)
            world.action.thread.join(20)
        self.assertEqual((world.action.outcome, world.action.text), (ic.DONE, 'done.'))
        self.assertLess(math.dist(world.put_at[0], (1.0, -1.0)), 0.02)

    def hold_off(self, world, when):
        """The page is gone as soon as when() is true. Returns the outcome."""
        world.action.hold_off = lambda: 'no page' if when() else ''
        world.go()
        return world.action.outcome

    def test_pauses_while_driving(self):
        world = World()
        world.nav.slow = 1.0
        self.assertEqual(self.hold_off(world, lambda: world.nav.running), ic.PAUSED)
        self.assertFalse(world.nav.running)
        self.assertEqual(world.log, [('drive', 'the object')])

    def test_finishes_the_grip_before_it_pauses(self):
        world = World()
        self.assertEqual(self.hold_off(world, lambda: menu.GRIP in world.log), ic.PAUSED)
        self.assertEqual(world.log, [('drive', 'the object'), menu.GRIP])
        self.assertIsNotNone(world.grip.held)
        self.assertNotIn(world.thing.id, world.store.markers)
        self.assertEqual(world.action.gripped.id, world.thing.id)

    def test_pauses_a_drive_of_the_arm_action(self):
        world = World()
        world.action.spot_driver = types.SimpleNamespace(driving=True)
        self.assertEqual(self.hold_off(world, lambda: menu.PUT_INTO in world.log), ic.PAUSED)
        self.assertIsNotNone(world.grip.held)

    def test_refused(self):
        def full(world):
            world.grip.held = types.SimpleNamespace(grip={})

        def no_box(world):
            world.store.delete_marker(world.box.id)

        def in_3d(world):
            world.mapping.mode = '3D'
        for prepare in (full, no_box, in_3d):
            world = World()
            prepare(world)
            with self.assertRaises(Refused, msg=prepare.__name__):
                world.action.start(world.thing)
            self.assertEqual(world.log, [])


class DeepContainer(unittest.TestCase):
    """A box with dividers and handles, seen over the held object: from the middle of what stands out one gets a divider or
    the back edge, which is why it was not put in."""

    def test_the_front_rim(self):
        folder = os.path.join(DATA, 'deep_container_scene')

        def read(name):
            with open(os.path.join(folder, name)) as file:
                return json.load(file)
        depth = cv2.imread(os.path.join(folder, 'depth.png'), cv2.IMREAD_UNCHANGED)
        K_scene, servos, pose = np.array(read('camera_info.json')['k']).reshape(3, 3), read('servos.json'), read('pose.json')['map']
        pulses = np.array([servos[str(i)] for i in range(1, 6)], float)

        def measure(x, y, with_rim):
            try:
                return types.SimpleNamespace(rim=find_rim(x, y, depth, K_scene, pulses)), False
            except NoRim as e:
                return types.SimpleNamespace(rim=e), False
        # as the search had noted it: its front is right, and it is far too deep
        outline = [[0.70, -1.17], [1.087, -0.67], [0.689, -0.34], [0.275, -0.588]]
        for dx, dy in ((0, 0), (0.05, 0.0), (0.0, 0.05), (-0.05, -0.05)):
            store = AnnotationStore()
            store.set_detections('search', [dict(id=1, kind=CONTAINER, x=0.628 + dx, y=-0.704 + dy, height=0.232, size=[0.69, 0.64],
                                                 outline=[[x + dx, y + dy] for x, y in outline])])
            action = ic.IntoClosest(
                store, None, types.SimpleNamespace(place=lambda: (pose['x'], pose['y'], pose['yaw'])),
                types.SimpleNamespace(held=types.SimpleNamespace(grip={}), mover=types.SimpleNamespace(read=lambda: pulses)),
                types.SimpleNamespace(K=K_scene, camera=types.SimpleNamespace(image_width=640, image_height=400),
                                      measure=measure), None, None)
            rim = measure(*action.container_in(depth.astype(float), next(iter(store.markers.values()))), True)[0].rim
            self.assertAlmostEqual(rim.point[0], 575, delta=20)             # the lidar: 53 to 58 cm
            self.assertAlmostEqual(rim.height, 234, delta=6)
            self.assertAlmostEqual(rim.opening, 295, delta=20)
            # a low one that should be there is not this box
            low = store.markers[next(iter(store.markers))]
            with self.assertRaises(Refused):
                action.container_in(depth.astype(float), dataclasses.replace(low, height=0.05))


class SavedScenes(unittest.TestCase):
    """The containers of the saved scenes, looked for from a place in the map that is 8 cm off."""

    def test_found_again(self):
        found = all_of_them = 0
        for name, view, _ in scenes():
            depth, K_scene = view.depth, view.K
            with open(os.path.join(DATA, name, 'servos.json')) as file:
                servos = json.load(file)
            pulses = np.array([servos[str(i)] for i in range(1, 6)], float)
            finds = [f for f in find_things(view) if f.kind == CONTAINER and f.distance < 1300 and not f.cut_off]
            # the same image each time
            same = mock.patch.multiple(ic, View=lambda *args, view=view: view, find_things=lambda v, all_=finds: all_)
            same.start()
            for f in finds:
                all_of_them += 1
                off = np.array([0.08, 0.0])
                store = AnnotationStore()
                store.set_detections('search', [dict(id=1, kind=f.kind, x=f.center[0] / 1000 + off[0], y=f.center[1] / 1000,
                                                     outline=(np.array(f.outline) / 1000 + off).tolist(),
                                                     height=f.height / 1000, size=[s / 1000 for s in f.size])])
                thing, = store.markers.values()

                def measure(x, y, with_rim):
                    try:
                        return types.SimpleNamespace(rim=find_rim(x, y, depth, K_scene, pulses)), False
                    except NoRim as e:
                        return types.SimpleNamespace(rim=e), False
                size = types.SimpleNamespace(image_width=depth.shape[1], image_height=depth.shape[0])
                action = ic.IntoClosest(
                    store, None, types.SimpleNamespace(place=lambda: (0.0, 0.0, 0.0)),
                    types.SimpleNamespace(held=None, mover=types.SimpleNamespace(read=lambda: pulses)),
                    types.SimpleNamespace(K=K_scene, camera=size, measure=measure), None, None)
                try:
                    found += isinstance(measure(*action.container_in(depth, thing), True)[0].rim, Rim)
                except Refused:
                    pass
            same.stop()
        self.assertGreater(all_of_them, 3)
        self.assertGreaterEqual(found, all_of_them - 1)


if __name__ == '__main__':
    unittest.main()
