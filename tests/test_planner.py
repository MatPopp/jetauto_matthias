"""The planner in a process of its own (grip/planner.py). Nothing real is moved."""
import os
import time
import unittest

import numpy as np

from helpers import IMAGING, K
from jetauto_panel.grip.plan import place_to_stand, plan_let_go_here, plan_put_into
from jetauto_panel.grip.planner import Planner
from jetauto_panel.navigation import into_closest as ic, tidy as td
from jetauto_panel.navigation.annotations import CONTAINER, OBJECT, AnnotationStore
from test_into_closest import marker, room as map_of
from test_put_into import container, held_object


class Stop(Exception):
    pass


class OwnProcess(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.planner = Planner(processes=True).warm_up()

    @classmethod
    def tearDownClass(cls):
        cls.planner.close()

    def test_same_plan_as_here(self):
        held, rim = held_object(), container(230, 60, opening=150, width=240)
        here = plan_put_into(held, rim, IMAGING)
        there = self.planner.call(plan_put_into, held, rim, IMAGING)
        self.assertEqual(here.problem, '')
        for name in ('problem', 'tilt', 'inwards', 'target', 'reaches_middle'):
            self.assertEqual(getattr(there, name), getattr(here, name), name)
        np.testing.assert_allclose(there.path, here.path)
        np.testing.assert_allclose(np.reshape(there.way, (-1, 5)), np.reshape(here.way, (-1, 5)))
        # what is free comes with the plan
        for q in [*here.path, IMAGING, (500, 200, 400, 300, 500)]:
            q = np.array(q, float)
            self.assertEqual(there.free(q), here.free(q), q)

    def test_the_other_calls(self):
        held, rim = held_object(), container(600, 60, opening=150, width=240)
        distance, _ = self.planner.call(place_to_stand, held, rim, IMAGING)
        self.assertEqual(distance, place_to_stand(held, rim, IMAGING)[0])
        near = container(230, 60, opening=150, width=240)
        now = plan_put_into(held, near, IMAGING).path[0]
        there = self.planner.call(plan_let_go_here, held, near, now)
        np.testing.assert_allclose(there.path, plan_let_go_here(held, near, now).path)
        self.assertTrue(there.free(there.path[1]))

    def test_places_in_the_map(self):
        store = AnnotationStore()
        store.set_detections('search', [marker(1, OBJECT, 1.0, 0.0), marker(2, OBJECT, 0.5, 0.0), marker(3, CONTAINER, 2.0, 0.5, 0.3)])
        thing, other, box = markers = list(store.markers.values())
        room = ic.Room(map_of())
        here = ic.place_to_stand(room, (0, 0, 0), thing, [other, box])
        self.assertIsNotNone(here)
        self.assertEqual(self.planner.call(ic.place_to_stand, room, (0, 0, 0), thing, [other, box]), here)
        self.assertEqual(self.planner.call(ic.can_be_put_away, room, (0, 0, 0), thing, markers), '')
        points, in_view = np.array([[1.0, 0.0], [1.2, 0.1]]), td.SeenFloor(K, (640, 400))
        here = td.place_to_look(points, room, (0, 0, 0), markers, in_view)
        self.assertEqual(self.planner.call(td.place_to_look, points, room, (0, 0, 0), markers, in_view), here)

    def test_it_is_another_process(self):
        self.assertNotEqual(self.planner.call(os.getpid), os.getpid())

    def test_stop_ends_the_waiting(self):
        def check():
            if time.monotonic() > begin + 0.2:
                raise Stop()
        self.planner.call(os.getpid)                  # the worker is up
        begin = time.monotonic()
        with self.assertRaises(Stop):
            self.planner.call(time.sleep, 2.0, check=check)
        self.assertLess(time.monotonic() - begin, 1.0)

    def test_a_dead_worker_is_replaced(self):
        first = self.planner.call(os.getpid)
        self.planner.pool.submit(os._exit, 1)
        time.sleep(0.5)
        self.assertEqual(self.planner.call(os.getpid), os.getpid())      # meanwhile here
        self.assertNotIn(self.planner.call(os.getpid), (first, os.getpid()))


class Here(unittest.TestCase):
    def test_without_a_process(self):
        self.assertEqual(Planner().warm_up().call(os.getpid), os.getpid())


if __name__ == '__main__':
    unittest.main()
