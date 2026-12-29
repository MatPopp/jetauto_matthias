"""What went wrong in the fourth run on the robot, 2026-12-29 (feature_definitions/put_into_closest.md): places, sizes and angles are
those of the recording. No ROS runs and nothing moves."""
import math
import threading
import time
import types
import unittest
from unittest import mock

import cv2
import numpy as np

from helpers import IMAGING, K, render_solids
from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.looker import ArmLooker
from jetauto_panel.arm.mover import Blocked
from jetauto_panel.drive.spot_driver import ToPlace
from jetauto_panel.grip import grip_object as go
from jetauto_panel.grip.grip_widget import still_there
from jetauto_panel.navigation import into_closest as ic
from jetauto_panel.navigation.annotations import CONTAINER, OBJECT, AnnotationStore, Marker
from jetauto_panel.search.floor import View
from jetauto_panel.search.memory import SEEN, Entry, Memory, Sighting, overlap
from test_put_here import DT
from test_into_closest import World, marker

OLD = [[0.01, -1.279], [0.075, -1.215], [0.066, -1.176], [-0.037, -1.033], [-0.07, -1.004], [-0.094, -1.009], [-0.136, -1.044], [-0.012, -1.273]]
RIGHT = [[0.036, -1.428], [0.383, -1.234], [0.241, -0.98], [-0.106, -1.174]]                       # marks 9 and 46 of the same box
TALL_OLD = [[0.431, -0.995], [0.592, -0.887], [0.598, -0.873], [0.5, -0.515], [0.36, -0.601], [0.175, -0.734], [0.097, -0.8], [0.126, -0.844]]
TALL = [[0.563, -1.054], [0.967, -0.768], [0.77, -0.491], [0.366, -0.777]]                           # 12 and 33


def true_overlap(a, b, scale=1000):
    """Counted in pixels."""
    low, masks = np.vstack([a, b]).min(0), []
    for outline in (a, b):
        mask = np.zeros((900, 900), np.uint8)
        cv2.fillPoly(mask, [np.int32((np.array(outline) - low) * scale + 5)], 1)
        masks.append(mask)
    return (masks[0] & masks[1]).sum() / min(m.sum() for m in masks)


def entry(number, outline, seen=SEEN + 3, last=0):
    outline = np.array(outline, float)
    size = tuple(sorted((float(v) for v in cv2.minAreaRect(outline.astype(np.float32))[1]), reverse=True))
    s = Sighting(CONTAINER, outline.mean(0), outline, size, 0.2, 0.7, 0.0, True)
    return Entry(number, CONTAINER, s.center, outline, size, 0.2, seen=seen, views=[s] * SEEN, recent=[s] * SEEN, last=last)


class Marks(unittest.TestCase):
    """The right mark of a box vanished into an old one beside it, twice: the robot waited 43 and 62 s before the box."""

    def test_overlap(self):
        rng = np.random.default_rng(1)
        pairs = [(OLD, RIGHT), (TALL_OLD, TALL), (OLD, TALL)]
        for _ in range(60):
            pairs.append(tuple(cv2.convexHull(rng.uniform(0, 0.4, (8, 2)).astype(np.float32) + shift)[:, 0] for shift in (0, rng.uniform(0, 0.3))))
        for a, b in pairs:
            for first, second in ((a, b), (b, a), (a[::-1], b)):
                self.assertAlmostEqual(overlap(first, second), true_overlap(a, b), delta=0.05)

    def test_the_one_seen_last_stays(self):
        for old, right in ((OLD, RIGHT), (RIGHT, OLD)):
            memory = Memory()
            memory.entries = [entry(9, old, seen=300, last=10), entry(46, right, last=50)]
            memory._join({id(memory.entries[1])})
            self.assertEqual([e.id for e in memory.entries], [46])
            np.testing.assert_allclose(memory.entries[0].outline, right)

    def test_one_image_is_not_enough(self):
        memory = Memory()
        memory.entries = [entry(9, RIGHT, seen=300, last=10), entry(46, OLD, seen=1, last=50)]
        memory._join({id(memory.entries[1])})
        self.assertEqual([e.id for e in memory.entries], [9])


class Vanishes(unittest.TestCase):
    def run_with(self, change, when):
        """change(store) as soon as when(world) is true."""
        world = World()
        done = []

        def watch():
            while not when(world) and world.action.running:
                time.sleep(0.005)
            change(world.store)
            done.append(True)
        with mock.patch.object(go, 'look_up', world.look_up):
            world.action.start(world.thing)
            thread = threading.Thread(target=watch, daemon=True)
            thread.start()
            world.action.thread.join(20)
        thread.join(5)
        self.assertTrue(done)
        return world

    @staticmethod
    def held(world):
        return world.grip.held is not None

    def test_another_id_while_something_is_held(self):
        def change(store):
            m = next(m for m in store.markers.values() if m.kind == CONTAINER)
            store.set_detections('search', [dict(id=77, kind=CONTAINER, x=m.x, y=m.y, outline=m.outline, height=m.height, size=m.size)])
        world = self.run_with(change, self.held)
        self.assertEqual(world.action.outcome, ic.DONE, world.action.text)

    def test_gone_from_the_map_but_the_camera_sees_it(self):
        world = self.run_with(lambda store: store.set_detections('search', []), self.held)
        self.assertEqual(world.action.outcome, ic.DONE, world.action.text)

    def test_a_hidden_map_has_no_containers(self):
        world = World()
        box = Marker(5, CONTAINER, 1.0, 1.0, outline=[[0.9, 0.9], [1.1, 0.9], [1.1, 1.1], [0.9, 1.1]], height=0.1)
        world.action.known = {5: box}
        self.assertTrue(world.action.gone(box))
        world.store.hide(True)
        self.assertEqual(world.action.boxes(), [])               # the map is not there


class Mouse(unittest.TestCase):
    """10 x 5 cm, gripped lengthwise: a finger came down on it. "Servo 3 is blocked", and the tidying ended."""

    def chain(self, wrong=()):
        chain = types.SimpleNamespace(robot=lambda: (0.0, 0.0, 0.49), wrong=list(wrong), in_base=lambda thing: ((190.0, 0.0), (190.0, 0.0)))
        return lambda thing, closing: ic.IntoClosest.right_way(chain, thing, types.SimpleNamespace(top=(190.0, 0.0, 0.0), closing_deg=closing))

    @staticmethod
    def thing(long, wide, turned):
        c, s = math.cos(turned), math.sin(turned)
        outline = np.array([[-long, -wide], [long, -wide], [long, wide], [-long, wide]]) / 2 @ np.array([[c, s], [-s, c]])
        return Marker(26, OBJECT, 0.0, 0.0, outline=outline.tolist(), height=0.03)

    def test_only_across(self):
        ok = self.chain()
        mouse = self.thing(0.102, 0.052, 0.49)                   # the robot looks along it
        self.assertFalse(ok(mouse, 164))                         # that was tried
        self.assertTrue(ok(mouse, 79))                           # that held it later
        self.assertTrue(ok(self.thing(0.05, 0.02, 0.49), 164))   # shorter than the fingers open
        self.assertTrue(ok(self.thing(0.08, 0.07, 0.49), 164))   # no long side

    def test_not_again_as_it_was_blocked(self):
        ok = self.chain(wrong=[math.radians(79) + 0.49])
        ball = self.thing(0.04, 0.04, 0.0)
        self.assertFalse(ok(ball, 79))
        self.assertFalse(ok(ball, 79 + 180 - 20))
        self.assertTrue(ok(ball, 120))

    def blocked(self, times):
        """A servo is blocked so many times on the way down."""
        world, tries = World(), []
        grip = world.grip
        take = grip.grip

        def down():
            tries.append(1)
            if len(tries) <= times:
                raise Blocked('Servo 3 is blocked: sent 497, reads 476 on the way down, went back up', 164.0)
            take()
        grip.grip = down
        world.go()
        return world, len(tries)

    def test_tries_another_grip_at_once(self):
        world, tries = self.blocked(1)
        self.assertEqual((world.action.outcome, tries), (ic.DONE, 2), world.action.text)

    def test_gives_up_after_the_second(self):
        world, tries = self.blocked(9)
        self.assertEqual((world.action.outcome, tries), (ic.NOT_GRIPPED, 2), world.action.text)
        self.assertTrue(world.action.blocked)


class Held(unittest.TestCase):
    """A plastic bag: the fingers touch each other, but it was lifted. It was let go twice. The ball and the lighter really lay there."""

    @staticmethod
    def picture(*things):
        """(labels, View) from above: things (x, y, height in mm, label or 0 if it was not recognised)."""
        solids = [(x - 12, x + 12, y - 12, y + 12, high) for x, y, high, _ in things]
        depth, labels = render_solids(np.array(IMAGING, float), solids), np.ones((400, 640), np.uint16)            # 1: the floor
        view = View(depth.astype(float), K, IMAGING)
        for x, y, high, label in things:
            u, v = geo.project((x, y, geo.FLOOR_Z + high), IMAGING, K)
            labels[(np.hypot(*(np.indices(labels.shape) - np.array([v, u])[:, None, None])) < 60) & (view.height > high - 8)] = label or 1
        return labels, view

    def decide(self, before, after):
        x, y, high, label = before[0]
        at = geo.project((x, y, geo.FLOOR_Z + high), IMAGING, K)
        return still_there(self.picture(*before), self.picture(*after), label - 1, [at, at], 0.5)

    def test_gone_from_the_floor_or_not(self):
        it, beside = (190, 0, 20, 2), (190, 70, 20, 3)
        self.assertFalse(self.decide([it], []))
        self.assertTrue(self.decide([it], [it]))
        self.assertTrue(self.decide([it], [(215, 15, 20, 2)]))                 # pushed a bit
        self.assertTrue(self.decide([it], [(200, 5, 20, 0)]))                  # not recognised, but the floor is not flat there
        self.assertFalse(self.decide([it, beside], [beside]))                  # that lay there before
        self.assertTrue(self.decide([it, beside], [it, beside]))


class ArmOverTheBox(unittest.TestCase):
    """After a put-in the gripper came down 2 cm inside the mark of the box, while the robot turned away."""
    BOX = [([[0.20, -0.16], [0.45, -0.16], [0.45, 0.16], [0.20, 0.16]], 200.0)]
    UP = np.array([500, 420, 300, 300, 500], float)

    def test_waits_until_it_has_backed_off(self):
        looking = np.array(IMAGING, float)
        clear = [ic.way_clear(self.UP, looking, (-back, 0.0, 0.0), (-back - 0.4, 0.3, 2.5), self.BOX) for back in (0.0, 0.10, 0.45)]
        self.assertEqual((clear[0], clear[-1]), (False, True))

    def test_not_if_it_turns_towards_it(self):
        looking = np.array(IMAGING, float)
        here = (0.30, -0.36, 0.0)                                # the box is to its left
        self.assertTrue(ic.way_clear(looking, looking, here, (0.30, -0.36, -0.6), self.BOX))
        self.assertFalse(ic.way_clear(looking, looking, here, (0.30, -0.36, math.pi / 2), self.BOX))

    def test_beyond(self):
        square = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], float)
        for outline in (square, square[::-1]):
            np.testing.assert_allclose(ic.beyond(outline, np.array([[0.5, 0.5], [1.5, 0.5], [0.5, -0.2]])), [-0.5, 0.5, 0.2])


class CameraOnTheWay(unittest.TestCase):
    """It looked down first, as at the end, while the robot still turned towards the object."""

    def looker(self, target):
        node = types.SimpleNamespace()
        looker = ArmLooker(node, None, types.SimpleNamespace(target=types.SimpleNamespace(in_base=lambda pose: target), pose=0, K=K, twist=(0, 0, 0)),
                           IMAGING)
        looker.widest = ic.ASIDE
        return looker

    def pan(self, angle, looker=None):
        """deg to the left it turns for something 70 cm away at this angle."""
        point = (700 * math.cos(angle), 700 * math.sin(angle), geo.FLOOR_Z + 15)
        looker = looker or self.looker(point)
        looker.follower.target.in_base = lambda pose: point
        q = looker.aim(np.array(IMAGING[:4], float), np.array(IMAGING[:4], float))
        x, y = (geo.camera_pose([*q, 500.0])[:3, 2])[:2]
        return math.degrees(math.atan2(y, x))

    def test_looks_at_it_from_where_the_robot_is(self):
        for deg in (-90, -40, 0, 40, 90):
            self.assertAlmostEqual(self.pan(math.radians(deg)), deg, delta=12)

    def test_waits_on_its_side_for_what_is_behind(self):
        looker = self.looker((0, 0, 0))
        for deg in (140, 170, -175, -170, 175, 130):
            self.assertGreater(self.pan(math.radians(deg), looker), 80, deg)
        self.assertLess(self.pan(math.radians(-130), looker), -80)


class BackingOff(unittest.TestCase):
    def test_12_cm_not_25(self):
        """The next thing lay to the side: it did not brake as it went on at once, but the chassis follows late."""
        for place in ((-0.2, 0.7, 1.6), (0.3, -0.8, -1.2), (-0.8, 0.3, 2.5)):
            drives = ToPlace(place, np.zeros((0, 2)), 0.02, (-0.16, 0.0, 0.0), None)
            pose, late, farthest, passed = np.zeros(3), [(0.0, 0.0, 0.0)] * 4, 0.0, None
            for step in range(1500):
                command = drives.step(step * DT, DT, tuple(pose), np.zeros((0, 2)), 0.0, None)
                if command.done:
                    break
                late.append((command.vx, command.vy, command.wz))
                vx, vy, wz = late.pop(0)
                c, s = math.cos(pose[2]), math.sin(pose[2])
                pose = pose + DT * np.array([c * vx - s * vy, s * vx + c * vy, wz])
                if drives.passed and passed is None:
                    passed = abs(command.vx)
                if abs(pose[2]) < 0.3:
                    farthest = min(farthest, pose[0])
            self.assertTrue(command.ok, command.text)
            self.assertLess(passed, 0.12)
            if place[0] > -0.5:
                self.assertGreater(farthest, -0.17, place)


if __name__ == '__main__':
    unittest.main()
