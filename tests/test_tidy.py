""""Tidy area" (navigation/tidy.py): what comes next, retries and pauses with a simulated chain, and one run with the real chain in
the simulated world. No ROS runs and nothing moves."""
import dataclasses
import math
import threading
import time
import types
import unittest
from unittest import mock

import numpy as np

from jetauto_panel.grip import grip_object as go
from jetauto_panel.grip.planner import Planner
from jetauto_panel.navigation import into_closest as ic
from jetauto_panel.navigation import tidy as td
from jetauto_panel.navigation.annotations import CONTAINER, OBJECT, AnnotationStore
from jetauto_panel.navigation.map_files import Refused

from helpers import K
from test_into_closest import World, marker, room


class Chain:
    """IntoClosest without any motion. fails: {(what, key of the thing or the container): how often}, what: grip, put or floor."""
    running, thread, hold_off = False, None, staticmethod(lambda: '')
    text = outcome = reason = ''
    box = stood = gripped = None
    blocked = no_way = False

    def __init__(self, store):
        self.store, self.fails, self.log, self.at, self.slow = store, {}, [], (0.0, 0.0, 0.0), 0.02
        self.error = 'did not work'
        self.no_nav = ''
        self.cancelled = threading.Event()
        self.grip = types.SimpleNamespace(held=None, busy=threading.Lock(), mover=types.SimpleNamespace(arm=np.zeros(5)),
                                          node=types.SimpleNamespace(get_logger=lambda: types.SimpleNamespace(info=lambda t: None)))
        self.nav = types.SimpleNamespace(place=lambda: self.at, check=self.check_nav)
        self.mapping = types.SimpleNamespace(mode='2D', state='running')
        self.click, self.planner = types.SimpleNamespace(K=K), Planner()
        self.size, self.map = lambda: (640, 400), ic.Room(room())
        self.room, self.robot = lambda: self.map, lambda: self.at

    def goes_on(self, on):
        pass

    def owed(self):
        return 0.0

    def back_off(self):
        pass

    def check_nav(self, pose):
        if self.no_nav:
            raise Refused(self.no_nav)

    def markers(self):
        return list(self.store.markers.values())

    def status(self):
        return self.text

    def still_held(self):
        return ' The object is still in the gripper.' if self.grip.held else ''

    def failing(self, what, key):
        left = self.fails.get((what, key), 0)
        self.fails[what, key] = left - 1
        return left > 0

    def launch(self, work):
        self.cancelled.clear()
        self.running = True

        def run():
            end = time.monotonic() + self.slow
            self.outcome = ''
            while time.monotonic() < end and not self.outcome:
                self.outcome = ic.STOPPED if self.cancelled.is_set() else ic.PAUSED if self.hold_off() else ''
                time.sleep(0.005)
            self.outcome = self.outcome or work()
            self.text = 'done.' if self.outcome == ic.DONE else f'ended: {self.error}.'
            self.running = False
        self.thread = threading.Thread(target=run, daemon=True)
        self.thread.start()

    def stop(self, reason='stopped', wait=False):
        self.reason = reason
        self.cancelled.set()

    def start(self, thing, clears=False):
        def work():
            self.log.append(('grip', thing.key))
            if self.failing('grip', thing.key):
                return ic.NOT_GRIPPED
            self.grip.held, self.gripped = thing, thing
            self.store.forget_marker(thing.id)
            return self.put(thing, (), None)
        self.launch(work)

    def carry(self, thing, skip=(), not_from=None):
        self.launch(lambda: self.put(thing, skip, not_from))

    def put(self, thing, skip, not_from):
        boxes = [m for m in ic.containers_near(self.markers(), thing) if m.id not in skip]
        self.box = boxes[0] if boxes else None
        if self.box is None:
            return ic.NOT_PUT
        self.stood = (0.0, 0.0)
        self.log.append(('put', self.box.key, 'other side' if not_from else ''))
        if self.failing('put', self.box.key):
            return ic.NOT_PUT
        self.grip.held = None
        return ic.DONE

    def set_down(self, x, y):
        def work():
            self.log.append(('floor', round(x, 2), round(y, 2)))
            thing, self.grip.held = self.grip.held, None
            add(self.store, dict(marker(thing.key, OBJECT, x, y)))      # the search finds it there
            return ic.DONE
        self.launch(work)

    def look_out(self, place, arm):
        def work():
            self.log.append('look')
            self.at, self.grip.mover.arm = place, np.array(arm, float)
            return ic.DONE
        self.launch(work)


def add(store, *items):
    there = [dict(id=m.key, kind=m.kind, x=m.x, y=m.y, outline=m.outline, height=m.height, size=m.size)
             for m in store.markers.values() if m.source == 'search']
    store.set_detections('search', there + list(items))


class Tidying(unittest.TestCase):
    def setUp(self):
        for name, value in (('SETTLED', 0.0), ('HELPLESS', 0.3)):
            patch = mock.patch.object(td, name, value)
            patch.start()
            self.addCleanup(patch.stop)
        self.store = AnnotationStore()
        self.area = self.store.add_area('rect', [(0.5, -1.0), (2.0, 1.0)])
        add(self.store, marker(1, OBJECT, 1.0, 0.0), marker(2, OBJECT, 1.6, 0.0), marker(3, OBJECT, 1.0, 2.0),
            marker(8, CONTAINER, 2.6, 0.0, 0.3, 0.1), marker(9, CONTAINER, 2.6, -1.8, 0.3, 0.1))
        self.chain = Chain(self.store)
        self.page, self.bad, self.touched, self.now = '', '', 0.0, 0.0
        self.searching = []
        self.tidy = td.Tidy(self.chain, self.store, start_search=lambda: self.searching.append(1) or '', no_page=lambda: self.page,
                            broken=lambda: self.bad, touched=lambda: self.touched, clock=lambda: self.now)
        self.tidy.WAITS = 0.02
        self.addCleanup(self.tidy.stop)

    def until(self, condition, seconds=15):
        end = time.monotonic() + seconds
        while not condition():
            self.assertLess(time.monotonic(), end, (self.chain.log, self.tidy.status()))
            time.sleep(0.01)

    def waiting(self):
        return self.tidy.text.startswith('Waiting') and not self.chain.running

    def keys(self):
        return {m.key for m in self.store.markers.values() if m.kind == OBJECT}

    def actions(self):
        return [e for e in self.chain.log if e != 'look']

    def test_everything_in_the_area_the_nearest_first(self):
        self.tidy.start(self.area)
        self.assertEqual(self.store.tidied, self.area.id)
        self.until(self.waiting)
        self.assertEqual(self.chain.log, [('grip', '1'), ('put', '8', ''), ('grip', '2'), ('put', '8', ''), 'look'])
        self.assertEqual(self.keys(), {'3'})                     # outside the area
        self.assertIn('2 put away', self.tidy.status())
        self.assertRegex(self.tidy.status(), r'[1-9]\d* % of the area is in view')
        self.assertEqual(self.searching, [1])
        # a new one while it waits
        add(self.store, marker(5, OBJECT, 1.2, 0.5))
        self.until(lambda: self.tidy.done == 3)
        self.until(self.waiting)
        self.assertEqual(self.chain.log.count('look'), 1)        # it still looks from there
        self.tidy.stop('STOP', wait=True)
        self.assertIn('Ended: STOP', self.tidy.status())
        self.assertIsNone(self.store.tidied)

    def test_a_new_thing_is_left_alone_for_a_moment(self):
        with mock.patch.object(td, 'SETTLED', 1.5):
            self.tidy.start(self.area)
            time.sleep(0.5)
            self.assertEqual(self.chain.log, [])
            self.now = 1.6
            self.until(lambda: self.tidy.done == 2)

    def test_the_moment_begins_again_if_the_thing_is_moved(self):
        with mock.patch.object(td, 'SETTLED', 1.5):
            self.tidy.area = self.area
            self.assertIsNone(self.tidy.next_thing())
            self.now, thing = 1.0, self.tidy.things()[0]
            shift = lambda by: self.store.markers.update({thing.id: dataclasses.replace(thing, x=thing.x + by)})
            shift(0.02)                                          # measured better
            self.tidy.notice()
            shift(0.12)                                          # somebody has moved it
            self.tidy.notice()
            self.now = 1.6
            self.assertNotIn(self.tidy.next_thing().id, (None, thing.id))
            since = {i: since for i, (_, since) in self.tidy.since.items()}
            self.assertEqual((since.pop(thing.id), set(since.values())), (1.0, {0.0}))

    def test_the_moment_also_passes_while_something_else_is_done(self):
        with mock.patch.object(td, 'SETTLED', 1.5):
            self.tidy.start(self.area)
            self.now, self.chain.slow = 1.6, 0.6
            self.until(lambda: self.chain.running)
            add(self.store, marker(9, OBJECT, 0.9, -0.3))
            new = next(m.id for m in self.store.markers.values() if m.key == '9')
            self.until(lambda: new in self.tidy.since)
            self.assertTrue(self.chain.running)

    def test_tries_again_later_and_later(self):
        self.chain.fails['grip', '1'] = 3
        self.tidy.start(self.area)
        self.until(self.waiting)
        tries = lambda: self.chain.log.count(('grip', '1'))
        self.assertEqual((tries(), self.tidy.done), (1, 1))
        self.assertIn('1 waits for a retry', self.tidy.status())
        for wait, count in ((60, 2), (120, 3)):
            self.now += wait - 1
            time.sleep(0.15)
            self.assertEqual(tries(), count - 1)
            self.now += 2
            # written down, not only tried
            self.until(lambda: tries() == count and self.tidy.failures.places[0][2] == count)
        # then it is left alone, until somebody moves it
        self.now += 5000
        time.sleep(0.2)
        self.assertEqual(tries(), 3)
        self.assertIn('1 left alone until moved (did not work)', self.tidy.status())
        self.store.forget_marker(next(m.id for m in self.store.markers.values() if m.key == '1'))
        add(self.store, marker(7, OBJECT, 1.0, 0.2))
        self.until(lambda: self.tidy.done == 2)
        self.assertNotIn('left alone', self.tidy.status())

    def test_other_side_then_the_next_container(self):
        self.chain.fails['put', '8'] = 2
        self.tidy.start(self.area)
        self.until(lambda: self.tidy.done == 1)
        self.assertEqual(self.chain.log[:4], [('grip', '1'), ('put', '8', ''), ('put', '8', 'other side'), ('put', '9', '')])

    def test_no_container_works(self):
        self.chain.fails.update({('put', '8'): 4, ('put', '9'): 4})
        self.store.delete_marker(next(m.id for m in self.store.markers.values() if m.key == '2'))
        self.tidy.start(self.area)
        self.until(self.waiting)
        self.assertEqual([e[0] for e in self.actions()], ['grip'] + 8 * ['put'] + ['floor'])
        self.assertEqual(self.chain.log[5], 'look')              # it has looked over the area before the second round
        x, y = self.actions()[-1][1:]
        self.assertTrue(self.area.contains(x, y))
        self.assertIn('1 waits for a retry', self.tidy.status())
        self.now += 61
        self.until(lambda: self.tidy.done == 1)
        self.assertEqual(self.keys(), {'3'})

    def test_clears_the_way_to_the_containers(self):
        """2026-12-29: with things before both boxes it put nothing away for two minutes, and held the first thing."""
        add(self.store, marker(4, OBJECT, 1.9, 0.0))             # thing 1 is nearer to the robot, 2 and 4 are before the container
        self.store.forget_marker(next(m.id for m in self.store.markers.values() if m.key == '9'))
        put, put_down = self.chain.put, self.chain.set_down

        def blocked(*args):
            before = [m for m in self.chain.markers() if m.kind == OBJECT and self.tidy.blocks(m) and self.area.contains(m.x, m.y)]
            if not before:
                return put(*args)
            self.chain.no_way, self.chain.box = True, None
            return ic.NOT_PUT
        self.chain.put = blocked
        self.chain.set_down = lambda x, y: (setattr(self.chain, 'no_way', False), put_down(x, y))
        with mock.patch.object(td, 'places_to_put', lambda *a: [(0.6, 0.2 * len(self.chain.log) - 0.8)]):
            self.tidy.start(self.area)
            self.until(lambda: self.tidy.done == 3)
        self.assertNotIn('look', self.chain.log[:5])
        self.assertEqual([e[1] for e in self.chain.log if e[0] == 'grip'][:3], ['1', '2', '4'])        # not 1 again
        self.assertEqual(self.tidy.failures.places, [])          # without waiting for a minute
        self.assertFalse(self.tidy.clearing)

    def test_retry_times_go_on_after_putting_down(self):
        self.chain.fails.update({('put', '8'): 99, ('put', '9'): 99})
        self.tidy.start(self.area)
        self.until(self.waiting)
        self.now += 61
        self.until(lambda: [p[2] for p in self.tidy.failures.places] == [2, 2])
        self.assertEqual(sum(e[0] == 'floor' for e in self.actions()), 4)
        self.now += 61
        time.sleep(0.2)
        self.assertEqual(sum(e[0] == 'floor' for e in self.actions()), 4)          # 2 minutes now

    def test_no_place_to_put_it_down(self):
        self.chain.fails.update({('put', '8'): 99, ('put', '9'): 99})
        places = [[], [], [(1.0, 0.5)]]
        with mock.patch.object(td, 'places_to_put', lambda *a: places.pop(0) if places else [(1.0, 0.5)]):
            self.tidy.start(self.area)
            self.until(lambda: 'no free place' in self.tidy.status())
            self.assertIn('still in the gripper', self.tidy.status())
            self.until(lambda: ('floor', 1.0, 0.5) in self.chain.log)

    def test_pauses_without_a_page_and_goes_on(self):
        self.chain.slow = 0.4
        self.tidy.start(self.area)
        self.until(lambda: self.chain.running)
        self.page = 'no page is open'
        self.until(lambda: self.tidy.text.startswith('Paused: no page'))
        self.assertEqual(self.chain.log, [])
        self.page, self.chain.slow = '', 0.02
        self.until(lambda: self.tidy.done == 2)
        self.assertEqual(self.tidy.failures.places, [])          # it had not failed

    def test_pauses_with_something_held_and_goes_on_with_it(self):
        self.chain.fails['put', '8'] = 1
        put = self.chain.put

        def interrupted(*args):
            outcome = put(*args)
            if outcome == ic.NOT_PUT:
                self.page = 'no page is open'
            return outcome
        self.chain.put = interrupted
        self.tidy.start(self.area)
        self.until(lambda: self.tidy.text.startswith('Paused: no page'))
        self.assertIn('still in the gripper', self.tidy.status())
        self.page = ''
        self.until(lambda: self.tidy.done == 2)
        self.assertEqual(self.chain.log[:3], [('grip', '1'), ('put', '8', ''), ('put', '8', 'other side')])

    def test_pauses_without_container_and_without_lidar(self):
        self.tidy.start(self.area)
        self.until(self.waiting)
        self.chain.no_nav = 'No lidar data'
        self.until(lambda: 'Paused: No lidar data' in self.tidy.status())
        self.chain.no_nav, since = '', time.monotonic()
        self.until(self.waiting)
        self.assertGreater(time.monotonic() - since, td.STEADY - 0.2)        # the place in the map may still be wrong
        boxes = [m for m in self.store.markers.values() if m.kind == CONTAINER]
        for m in boxes:
            self.store.forget_marker(m.id)
        self.until(lambda: 'no container in the map' in self.tidy.status())
        add(self.store, marker(8, CONTAINER, 2.6, 0.0, 0.3, 0.1))
        self.until(self.waiting)

    def ends(self, action, text, slow=0.5):
        self.chain.slow = slow
        self.tidy.start(self.area)
        self.until(lambda: self.chain.running)
        action()
        self.until(lambda: not self.tidy.running, 3)
        self.assertIn(text, self.tidy.status())
        self.assertIsNone(self.store.tidied)
        self.assertFalse(self.chain.running)

    def test_ends_by_the_user(self):
        def touch():
            self.touched = time.monotonic()
        for action, text in ((lambda: self.tidy.stop('STOP'), 'Ended: STOP'), (lambda: self.chain.stop('STOP'), 'Ended: STOP'),
                             (touch, 'Ended: a joystick was touched')):
            self.ends(action, text)
        self.ends(lambda: self.store.delete_area(self.area.id), 'Ended: the area was deleted')

    def test_ends_with_the_board(self):
        self.ends(lambda: setattr(self, 'bad', 'The board driver does not answer'), 'does not answer')

    def test_ends_with_a_blocked_servo(self):
        self.chain.fails['grip', '1'] = 1
        self.chain.error = 'Servo 3 is blocked: sent 400, is at 350'
        self.ends(lambda: None, 'Servo 3 is blocked', slow=0.05)
        self.assertEqual(self.chain.log, [('grip', '1')])
        self.assertIsNone(td.BROKEN.search('the fingers closed without resistance to 3 mm (servo at 655, commanded 660)'))

    def test_refused(self):
        def held():
            self.chain.grip.held = types.SimpleNamespace(grip={})

        def running():
            self.chain.running = True
        for prepare in (held, running, lambda: setattr(self, 'page', 'no page'), lambda: setattr(self.chain, 'no_nav', 'No lidar')):
            self.setUp()
            prepare()
            with self.assertRaises(Refused):
                self.tidy.start(self.area)
            self.assertFalse(self.tidy.running)


class Places(unittest.TestCase):
    def setUp(self):
        self.store = AnnotationStore()
        self.in_view = td.SeenFloor(K, (640, 400))

    def test_looks_at_the_area_and_not_at_a_wall(self):
        area = self.store.add_area('rect', [(1.0, 0.0), (1.8, 0.8)])
        points = td.points_in(area)
        free = ic.Room(room())
        place = td.place_to_look(points, free, (0.0, 0.0, 0.0), [], self.in_view)
        self.assertGreater(td.share_in_view(points, place, free, self.in_view), 0.6)
        wall = ic.Room(room([(0.8, 0.85, -0.6, 1.2)]))
        place = td.place_to_look(points, wall, (0.0, 0.0, 0.0), [], self.in_view)
        self.assertGreater(td.share_in_view(points, place, wall, self.in_view), 0.6)

    def test_puts_down_away_from_everything(self):
        area = self.store.add_area('rect', [(0.5, -0.5), (1.5, 0.5)])
        add(self.store, marker(1, OBJECT, 0.8, 0.0), marker(2, CONTAINER, 1.4, 0.4, 0.3, 0.1))
        things = list(self.store.markers.values())
        spots = td.places_to_put(area, ic.Room(room([(0.5, 0.6, -0.5, 0.5)])), (0.0, 0.0, 0.0), things)
        self.assertEqual(len(spots), td.SPOTS)
        for x, y in spots:
            self.assertTrue(area.contains(x, y))
            self.assertGreaterEqual(x, 0.6 + td.CLEAR - 0.06)
            self.assertGreaterEqual(ic.distance_to(things[0], (x, y)), td.CLEAR)
            self.assertGreaterEqual(ic.distance_to(things[1], (x, y)), td.FROM_BOXES[0])


class RealChain(unittest.TestCase):
    def test_one_thing_in_the_simulated_world(self):
        world = World()
        area = world.store.add_area('rect', [(1.0, -0.5), (2.0, 0.5)])
        tidy = td.Tidy(world.action, world.store)
        with mock.patch.object(go, 'look_up', world.look_up), mock.patch.object(td, 'SETTLED', 0.0):
            tidy.start(area)
            end = time.monotonic() + 30
            while not (tidy.text.startswith('Waiting') and not world.action.running) and tidy.running and time.monotonic() < end:
                time.sleep(0.05)
            text = tidy.status()
            tidy.stop('STOP', wait=True)
        self.assertIn('1 put away. Waiting', text)
        self.assertEqual(world.log[-1], ('drive', 'the place to look from'))
        self.assertEqual(list(world.driven_with[-1]), list(td.WATCH))
        self.assertEqual(world.action.outcome, ic.DONE)
        self.assertEqual(world.action.hold_off(), '')


if __name__ == '__main__':
    unittest.main()
