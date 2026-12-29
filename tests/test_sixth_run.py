#!/usr/bin/env python3
# encoding: utf-8
"""Situations of the sixth and fifth recorded run, 2026-12-29 (data/sixth_run: images, regions of the network, place of the robot)."""
import json
import math
import os
import time
import types
import unittest
from unittest import mock

import cv2
import numpy as np

from helpers import K
from jetauto_panel.arm import geometry as geo
from jetauto_panel.grip import suggestion, suggestion_fast
from jetauto_panel.grip.grip_widget import GripWidget
from jetauto_panel.navigation import into_closest as ic
from jetauto_panel.navigation.annotations import Marker
from jetauto_panel.robot.lidar_watch import LidarWatch
from jetauto_panel.search.detector import measure
from jetauto_panel.search.finder import CONTAINER, LOWEST, OBJECT, partly_covered
from jetauto_panel.search.floor import View
from jetauto_panel.search.memory import EMPTY, SEEN, Memory
from jetauto_panel.search.search_node import CLOSED, without_held

from test_into_closest import Plan, World

FOLDER = os.path.join(os.path.dirname(__file__), '..', 'data', 'sixth_run')
FALSE, GREY, CARDBOARD = 97, 33, 57                          # marks of the map back then


class Shots(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with open(os.path.join(FOLDER, 'finds.json')) as f:
            saved = json.load(f)
        cls.images, cls.marks = saved['images'], saved['marks']

    def shot(self, name):
        """(finds, view, pose)"""
        s = self.images[name]
        depth = cv2.imread(os.path.join(FOLDER, name + '_depth.png'), cv2.IMREAD_UNCHANGED).astype(float)
        view = View(without_held(depth, s['gripper']), K, np.array(s['servos'], float))
        regions = []
        for r in s['regions']:
            mask = np.zeros(depth.shape, np.uint8)
            cv2.fillPoly(mask, [np.array(c, np.int32) for c in r['contours']], 1)
            regions.append((mask > 0, r['score'], r['label']))
        rgb = cv2.imread(os.path.join(FOLDER, name + '_rgb.jpg'))
        return measure(regions, view, rgb, s['gripper'] > CLOSED), view, tuple(s['robot'])


class FlatThings(Shots):
    def low(self, name):
        """What measures less than 5 mm: which of it counts?"""
        return [bool(f.extra['flat']) for f in self.shot(name)[0] if f.kind == OBJECT and f.height < LOWEST and not f.cut_off]

    def test_from_afar_pens_count(self):
        for name in ('pen', 'pens'):
            self.assertEqual(self.low(name), [True], name)

    def test_a_bag_without_readings_counts(self):
        self.assertIn(True, self.low('bag'))

    def test_gloss_and_wood_grain_do_not(self):
        for name in ('gloss', 'grain', 'grain_far'):
            self.assertTrue(self.low(name), name)
            self.assertNotIn(True, self.low(name), name)

    def test_the_held_toy_does_not(self):
        self.assertNotIn(True, self.low('nose'))

    def test_the_pens_get_into_the_map(self):
        """They lay there for 40 s until they were noted."""
        finds, view, pose = self.shot('pens_far')
        memory = Memory()
        for _ in range(SEEN):
            memory.update(finds, view, pose)
        self.assertEqual(len([e for e in memory.noted() if e.kind == OBJECT]), 2)

    def test_from_near_the_floor_is_known(self):
        """From afar it looked like a thing: three close views without height, and it goes."""
        finds, view, pose = self.shot('pen')
        memory = Memory()
        pen, = [f for f in finds if f.kind == OBJECT and f.height < LOWEST]
        for _ in range(2 * SEEN):
            memory.update([pen], view, pose)
        self.assertEqual(len(memory.noted()), 1)
        pen.extra.update(close=True, flat=False)
        for _ in range(SEEN):
            memory.update([pen], view, pose)
        self.assertEqual(memory.noted(), [])


class FalseBox(Shots):
    """The end of the grey box, seen past the cardboard one, became a third box between the two, and stayed for 11 minutes."""

    def containers(self, names):
        memory = Memory()
        memory.load(self.marks)
        for name in names:
            memory.update(*self.shot(name))
        return {e.id for e in memory.noted() if e.kind == CONTAINER}

    def test_a_partly_covered_container_makes_no_mark(self):
        finds, view, pose = self.shot('covered')
        boxes = [f for f in finds if f.kind == CONTAINER]
        self.assertTrue(any(partly_covered(f, view) for f in boxes))
        memory = Memory()
        for f in boxes:
            f.cut_off = False                                # the map got it when it was in the image as a whole
        for _ in range(SEEN):
            memory.update(finds, view, pose)
        self.assertEqual(len(memory.noted()), sum(not partly_covered(f, view) for f in boxes) + sum(
            f.kind == OBJECT and not f.cut_off for f in finds))

    def test_free_ones_do(self):
        finds, view, _ = self.shot('free')
        self.assertEqual([partly_covered(f, view) for f in finds if f.kind == CONTAINER], [False, False])

    def test_it_goes_when_the_floor_is_seen_there(self):
        self.assertIn(FALSE, self.containers(()))
        gap = [f'gap_{i}' for i in range(1, EMPTY + 1)]
        self.assertIn(FALSE, self.containers(gap[:-1]))
        self.assertEqual(self.containers(gap) & {FALSE, GREY, CARDBOARD}, {GREY, CARDBOARD})

    def test_the_real_one_stays_though_its_mark_is_beside_it(self):
        self.assertIn(GREY, self.containers(['gap_1', 'grey_1', 'grey_2'] * EMPTY))


    def seen_from(self, name, number):
        """Does the robot, before it puts something in, notice that there is no box?"""
        marks = [Marker(int(m['id']), m['kind'], m['x'], m['y'], source='search', outline=m['outline'], height=m['height'], size=m['size'])
                 for m in self.marks if m['kind'] == CONTAINER]
        box, = [m for m in marks if m.id == number]
        s = self.images[name]
        depth = cv2.imread(os.path.join(FOLDER, name + '_depth.png'), cv2.IMREAD_UNCHANGED)
        depth = without_held(depth.astype(float), s['gripper']).astype(np.uint16)
        return ic.not_there(depth, K, np.array(s['servos'], float), box, [m.outline for m in marks if m is not box], tuple(s['robot']))

    def test_the_robot_notices_it_before_putting_in(self):
        for name in ('gap_1', 'gap_2', 'gap_3', 'gap_4', 'gap_5'):
            self.assertTrue(self.seen_from(name, FALSE), name)
        for name in ('gap_1', 'gap_2', 'grey_1', 'grey_2'):
            self.assertFalse(self.seen_from(name, GREY), name)
        for name in ('gap_4', 'gap_5'):
            self.assertFalse(self.seen_from(name, CARDBOARD), name)


class Grips(unittest.TestCase):
    def test_flat_things_are_felt_for(self):
        """It never felt for the floor in this run: the fingertips were planned 3.7 - 5.5 mm above it, the limit was 3.5."""
        for width, top, target in ((12, 12, 4.3), (17, 17, 5.0), (22, 12, 3.7), (17, 9, 5.5), (30, 32, 5.1), (27, 23, 5.1)):
            plan = types.SimpleNamespace(top=(200, 0, geo.FLOOR_Z + top), target=(200, 0, geo.FLOOR_Z + target), grip={'width': width})
            with mock.patch('jetauto_panel.grip.grip_widget.is_level', lambda plan: True):
                self.assertTrue(GripWidget.can_feel(GripWidget, plan), (width, top, target))

    def test_the_floor_is_not_outlined(self):
        """Its outline in color took 0.9 of the 1.1 s of a grip search."""
        rgb = cv2.imread(os.path.join(FOLDER, 'bag_rgb.jpg'))
        depth = cv2.imread(os.path.join(FOLDER, 'bag_depth.png'), cv2.IMREAD_UNCHANGED)
        a, b = (m.suggest_grips(rgb, depth, K) for m in (suggestion, suggestion_fast))
        for result in (a, b):
            large = [i for i, o in enumerate(result.objects) if suggestion.is_large(o.mask, suggestion.GripConfig())]
            self.assertTrue(large)
            self.assertFalse([g for g in result.grips if g.object_index in large])
            self.assertTrue(result.grips)
        self.assertEqual([o.mask.sum() for o in a.objects], [o.mask.sum() for o in b.objects])


class Floor(unittest.TestCase):
    def test_too_near_after_the_place_in_the_map_was_corrected(self):
        """The lidar was back, and on the way to the free place the robot turned out to be 12 cm further: out of reach."""
        world = World()
        action, drives = world.action, []
        go_to = action.go_to

        def and_jumps(place, name, *args, **kwargs):
            result = go_to(place, name, *args, **kwargs)
            if not drives:
                x, y, yaw = world.at
                world.at = x + 0.13 * math.cos(yaw), y + 0.13 * math.sin(yaw), yaw
            drives.append(math.dist(action.robot()[:2], (place.x, place.y)))
            return result
        action.go_to = and_jumps
        world.grip.held = types.SimpleNamespace(grip={}, closing_deg=0.0)
        world.grip.config['correction_mm'] = (0, 0, 0)
        with mock.patch.object(ic, 'plan_place', lambda held, xy, *a, **k: Plan(xy)):
            action.set_down(1.0, -1.0)
            action.thread.join(20)
        self.assertEqual(len(drives), 2)
        self.assertLess(drives[0], 0.12)
        self.assertGreater(drives[1], 0.16)
        self.assertEqual(action.outcome, ic.DONE)


class Lidar(unittest.TestCase):
    """The USB hub dropped out for a moment. The driver kept the old device open and sent nothing any more."""

    def setUp(self):
        self.data, self.there, self.started, self.ended = True, True, [], []
        self.watch = LidarWatch(lambda: self.data, None, drivers=lambda: [(7, ['x/sclidar', '-a'], {'B': '1'})],
                                start=lambda *how: self.started.append(how), there=lambda: self.there)
        self.watch.end = self.ended.append

    def test_is_started_again_as_it_was(self):
        self.assertEqual(self.watch.look(0.0), '')
        self.data = False
        self.assertEqual(self.watch.look(4.0), '')
        self.assertIn('started again', self.watch.look(5.5))
        self.assertEqual((self.ended, self.started), ([7], [(['x/sclidar', '-a'], {'B': '1'})]))
        self.watch.look(20.0)
        self.assertEqual(len(self.started), 1)                   # it needs some seconds
        self.data = True
        self.assertEqual(self.watch.look(21.0), '')

    def test_not_for_ever_and_not_without_the_lidar(self):
        self.watch.look(0.0)
        self.data = self.there = False
        self.assertIn('not connected', self.watch.look(10.0))
        self.assertEqual(self.started, [])
        self.there = True
        for t in range(20, 200, 10):
            text = self.watch.look(float(t))
        self.assertEqual(len(self.started), LidarWatch.TRIES)
        self.assertIn('did not help', text)

    def test_not_before_it_has_ever_worked(self):
        self.data = False
        self.assertEqual(self.watch.look(100.0), '')
        self.assertEqual(self.started, [])


class RealDriver(unittest.TestCase):
    def test_a_program_is_found_ended_and_started_again(self):
        """With a stand-in for the driver."""
        import shutil
        import tempfile
        from jetauto_panel.robot import lidar_watch
        folder = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, folder)
        program = os.path.join(folder, 'sclidar_stand_in')
        shutil.copy('/bin/sleep', program)
        with mock.patch.object(lidar_watch, 'DRIVER', '/sclidar_stand_in'), mock.patch.object(lidar_watch, 'LOG', os.path.join(folder, 'log')):
            first = lidar_watch.start([program, '60'], {'MARK': 'yes'})
            time.sleep(0.2)
            watch = LidarWatch(lambda: False, None)
            watch.child = first
            watch.restart()
            time.sleep(0.2)
            self.assertIsNotNone(first.poll())
            (pid, command, environment), = lidar_watch.drivers()
            self.assertEqual((pid, command, environment), (watch.child.pid, [program, '60'], {'MARK': 'yes'}))
            watch.end(pid)
            self.assertEqual(lidar_watch.drivers(), [])


if __name__ == '__main__':
    unittest.main()
