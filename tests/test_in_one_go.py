"""From the grip into the container without a stop, and on to the next object (navigation/into_closest.py, grip/put_into.py),
in the simulated world of tools/tidy_sim.py. Nothing real is moved."""
import math
import sys
import threading
import time
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'tools'))
from helpers import fast_clock

try:
    import tidy_sim
    from jetauto_panel.grip import grip_object as go
    from jetauto_panel.navigation import into_closest as ic
    from jetauto_panel.navigation.annotations import CONTAINER, OBJECT, Marker
    from jetauto_panel.tracking import click_target_widget as ctw
except ImportError:
    tidy_sim = None

setUpModule, tearDownModule = fast_clock(2.0)
SCENE = dict(robot=(0.0, 0.0, 0.0), things=[(0.24, 0.0, 30)], boxes=[(0.85, 0.35, 0.30, 0.40, 0.2, 200)])


def box(x, y, long, wide, turned=0.0, height=0.2, number=1):
    corners = tidy_sim.Box(x, y, long, wide, turned, 1000 * height).corners()
    return Marker(number, CONTAINER, x, y, height=height, outline=corners.tolist())


class OnTheWay(unittest.TestCase):
    def make(self, steps=4, **changes):
        self.world = world = tidy_sim.World({**SCENE, **changes}, steps)
        look_up = mock.patch.object(go, 'look_up', world.look_up)
        look_up.start()
        self.addCleanup(look_up.stop)
        self.addCleanup(world.planner.close)
        self.addCleanup(setattr, world, 'closing', True)
        self.addCleanup(world.chain.stop)
        time.sleep(0.5)
        self.chain = world.chain
        return world

    def start(self):
        self.chain.goes_on(True)
        self.chain.start(next(m for m in self.chain.markers() if m.kind == OBJECT))

    def until(self, condition, seconds=30, text=''):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if condition():
                return
            time.sleep(0.02)
        self.fail(f'{text or "it did not happen"}: {self.chain.text} {self.world.events[-6:]}')

    def logged(self, text):
        return any(text in x for _, x in self.world.events)

    def ended(self):
        self.until(lambda: not self.chain.running, text='not ended')

    def stands(self):
        """It stands still within a second, and stays there."""
        time.sleep(0.8)
        there = self.world.chassis.true.copy()
        time.sleep(0.8)
        self.assertLess(np.abs(self.world.chassis.true - there).max(), 0.01)

    def test_puts_it_in_and_leaves_backing_off_to_the_next_drive(self):
        world = self.make()
        self.start()
        self.ended()
        self.assertEqual(self.chain.outcome, ic.DONE, self.chain.text)
        self.assertTrue(world.things[0].done)
        self.assertTrue(self.logged('in one go') and not self.logged('was not seen on the way'))
        self.assertEqual(world.hits, {})
        self.assertGreater(self.chain.owed(), 0.09)
        self.chain.launch(self.chain.back_off)
        self.ended()
        self.assertEqual(self.chain.owed(), 0.0)
        self.assertEqual(world.hits, {})

    def test_the_camera_finds_the_object_beside_its_place_in_the_map(self):
        world = self.make(robot=(0.0, 0.0, 0.0), things=[(0.70, 0.0, 30)], boxes=[(1.3, 0.6, 0.30, 0.40, 0.0, 200)])
        world.things[0].at = (0.70, 0.04)                          # the map does not know
        images, search = [], world.grip.find_grips

        def find_grips():
            search()
            images.append(min(math.dist(p.top[:2], np.multiply(ic.GOAL, 1000)) for p in world.grip.plans))
        world.grip.find_grips = find_grips
        with mock.patch.object(ic.Watch, 'SETTLE', 4.0):           # images are drawn slowly here
            self.start()
            self.until(lambda: world.held is not None or not self.chain.running)
        self.assertIsNotNone(world.held, self.chain.text)
        self.assertTrue(self.logged('on the way it was seen'))
        self.assertLess(images[-1], 40)                            # from there it has gripped

    def test_with_the_real_camera_picture_of_the_panel(self):
        """The simulated one hides what happens in the panel: there it ended with an error at the first drive."""
        world = self.make(things=[(0.70, 0.0, 30)], boxes=[(1.3, 0.6, 0.30, 0.40, 0.0, 200)])
        widget = ctw.ClickTargetWidget(world.arm, 'http://localhost/stream')
        follower, errors = widget.follower, []
        widget.on_info(types.SimpleNamespace(k=tidy_sim.K.flatten()))
        follower.K = tidy_sim.K
        black = np.zeros((400, 640, 3), np.uint8).tobytes()

        def feed():
            old = world.follower
            while not world.closing:
                follower.pose, follower.twist, follower.pulses = old.pose, old.twist, old.pulses
                follower.pose_time = time.monotonic()
                tick, depth = world.depth()
                wall = time.time() - (time.monotonic() - tick)
                header = types.SimpleNamespace(stamp=types.SimpleNamespace(sec=int(wall), nanosec=int(wall % 1 * 1e9)))
                widget.on_depth(types.SimpleNamespace(data=depth.tobytes(), height=400, width=640, encoding='16UC1', header=header))
                try:
                    follower.on_image(types.SimpleNamespace(encoding='bgr8', data=black, height=400, width=640, header=header))
                except Exception as e:
                    errors.append(e)
                time.sleep(0.01)
        threading.Thread(target=feed, daemon=True).start()
        time.sleep(0.5)
        for part in (world.put_into, world.spot_driver):
            part.odometry = follower
        world.looker.follower = world.grip.drive_closer.follower = follower
        self.chain.click = widget
        shown = []
        widget.camera.param.watch(lambda event: shown.append(event.new), 'crosshair')
        with mock.patch.object(ic.Watch, 'SETTLE', 4.0):
            self.start()
            self.until(lambda: world.held is not None or not self.chain.running)
        self.assertEqual(errors, [])
        self.assertFalse(self.logged('Showing the object failed'), world.events)
        self.assertIsNotNone(world.held, self.chain.text)
        self.assertTrue(self.logged('on the way it was seen'), world.events)
        self.assertTrue(shown)

    def test_tries_again_if_it_has_not_gripped(self):
        world = self.make()
        grip, tries = world.grip.grip, []

        def misses_once():
            tries.append(1)
            if len(tries) == 1:
                world.grip.let_go('the fingers have closed to 11 mm and touch each other')
                world.grip.say('Nothing between the fingers: the fingers touch each other.')
                return
            grip()
        world.grip.grip = misses_once
        self.start()
        self.ended()
        self.assertEqual((len(tries), self.chain.outcome), (2, ic.DONE), self.chain.text)
        self.assertTrue(world.things[0].done)

    def test_gives_up_after_the_second_time(self):
        world = self.make()
        world.grip.grip = lambda: (world.grip.let_go('they touch each other'), world.grip.say('Nothing between the fingers.'))
        self.start()
        self.ended()
        self.assertEqual(self.chain.outcome, ic.NOT_GRIPPED, self.chain.text)
        self.assertFalse(self.logged('into the container'))

    def test_one_image_is_enough_when_it_stands(self):
        world = self.make()
        put, pose = world.put_into, world.follower.pose
        put.at_place = None
        self.assertFalse(put.stands_since(pose))                   # not there yet
        put.at_place = 1.0
        self.assertTrue(put.stands_since(pose))
        self.assertFalse(put.stands_since(types.SimpleNamespace(x=pose.x - 20, y=pose.y, yaw=pose.yaw)))         # taken before

    def test_stop_with_the_object_on_the_way(self):
        world = self.make()
        self.start()
        self.until(lambda: self.logged('in one go'))
        time.sleep(1.0)
        self.chain.stop()
        self.ended()
        self.assertEqual(self.chain.outcome, ic.STOPPED)
        self.stands()
        self.assertIsNotNone(world.held)
        self.assertEqual(world.hits, {})

    def test_stop_while_it_drives_up_to_the_rim(self):
        world = self.make()
        self.start()
        self.until(lambda: self.logged('rim on the way:'))
        time.sleep(0.8)
        self.chain.stop()
        self.ended()
        self.stands()
        self.assertIsNotNone(world.held)
        self.assertEqual(world.hits, {})

    def test_a_touched_joystick_ends_it(self):
        world = self.make()
        self.start()
        self.until(lambda: self.logged('in one go'))
        time.sleep(1.0)
        world.widget.interrupt()
        self.ended()
        self.assertNotEqual(self.chain.outcome, ic.DONE)
        self.stands()
        self.assertIsNotNone(world.held)

    def test_the_rim_is_not_seen_on_the_way(self):
        world = self.make()
        with mock.patch.object(self.chain, 'rim_on_the_way', lambda *a: None):
            self.start()
            self.ended()
        self.assertTrue(self.logged('was not seen on the way'))
        self.assertEqual(self.chain.outcome, ic.DONE, self.chain.text)      # it has looked standing still
        self.assertTrue(world.things[0].done)
        self.assertEqual(world.hits, {})

    def test_the_arm_stays_above_the_container_if_it_cannot_back_off(self):
        """The next drive must not move the arm before the gripper is clear of the rim."""
        world = self.make()
        self.start()
        self.ended()
        self.assertEqual(self.chain.outcome, ic.DONE, self.chain.text)
        pose, pulses = world.chassis.true, world.pulses()
        behind = pose[:2] - 0.21 * np.array([math.cos(pose[2]), math.sin(pose[2])])
        with mock.patch.object(tidy_sim.World, 'lidar_loop', lambda s: None):
            wall = np.array([[-0.17, y] for y in np.linspace(-0.2, 0.2, 21)])
            keep = threading.Event()

            def something_behind():
                while not keep.wait(0.01):
                    world.lidar.points, world.lidar.scan_time = wall, time.monotonic()
            threading.Thread(target=something_behind, daemon=True).start()
            self.addCleanup(keep.set)
            self.chain.look_out((*behind, float(pose[2])), world.grip.config['imaging_pose'])
            self.ended()
        self.assertNotEqual(self.chain.outcome, ic.DONE)
        self.assertLess(np.abs(world.pulses() - pulses).max(), 15, self.chain.text)


class HeldThing(unittest.TestCase):
    def test_the_search_ignores_what_the_gripper_holds(self):
        from jetauto_panel.search.search_node import without_held
        depth = np.array([[180.0, 259.0, 261.0, 900.0]])
        self.assertEqual(without_held(depth, 520.0).tolist(), [[0.0, 0.0, 261.0, 900.0]])
        self.assertEqual(without_held(depth, 200.0).tolist(), depth.tolist())


class Places(unittest.TestCase):
    """Where it stands before a box."""

    def room(self):
        cells = np.zeros((100, 100), np.int8)
        info = types.SimpleNamespace(width=100, height=100, resolution=0.05,
                                     origin=types.SimpleNamespace(position=types.SimpleNamespace(x=-2.5, y=-2.5)))
        return ic.Room(types.SimpleNamespace(data=cells.ravel().tolist(), info=info))

    def test_square_before_the_side_and_far_enough_to_see_the_rim(self):
        turned = 0.3
        x, y, yaw = ic.place_before_box(self.room(), (0.0, 0.0, 0.0), box(1.0, 0.0, 0.3, 0.4, turned), [])
        self.assertAlmostEqual(math.remainder(4 * (yaw - turned), math.tau), 0.0, places=2)
        ahead = (tidy_sim.Box(1.0, 0.0, 0.3, 0.4, turned, 200).corners() - (x, y)) @ (math.cos(yaw), math.sin(yaw))
        self.assertGreater(ahead.min(), 0.46)

    def test_not_where_a_thing_is_in_the_way(self):
        thing = Marker(2, OBJECT, 0.70, 0.0, height=0.03, outline=[])
        free = ic.place_before_box(self.room(), (0.0, 0.0, 0.0), box(1.0, 0.0, 0.3, 0.4), [])
        place = ic.place_before_box(self.room(), (0.0, 0.0, 0.0), box(1.0, 0.0, 0.3, 0.4), [thing])
        self.assertAlmostEqual(free[2], 0.0, places=2)
        self.assertGreater(abs(place[2]), 1.0)                  # from another side

    def test_another_side(self):
        x, y, yaw = ic.place_before_box(self.room(), (0.5, 0.0, 0.0), box(1.0, 0.0, 0.3, 0.4), [], not_from=(0.5, 0.0))
        self.assertGreater(abs(yaw), 0.7)

    def test_only_with_room_to_turn(self):
        room, a, there = self.room(), box(1.0, 0.0, 0.3, 0.4), (0.38, 0.0, 0.0)
        near = Marker(2, OBJECT, 0.2, 0.18, height=0.03, outline=[])
        self.assertTrue(ic.room_to_turn(room, (0.0, 0.0, 0.0), there, a, []))
        self.assertFalse(ic.room_to_turn(room, (0.0, 0.0, 0.0), there, a, [near]))

    def test_a_round_one_is_no_box(self):
        circle = [(math.cos(t) * 0.15, math.sin(t) * 0.15) for t in np.linspace(0, math.tau, 24, endpoint=False)]
        self.assertFalse(ic.is_box(Marker(1, CONTAINER, 0.0, 0.0, outline=circle)))
        self.assertTrue(ic.is_box(box(1.0, 0.0, 0.3, 0.4, 0.3)))


if __name__ == '__main__':
    unittest.main()
