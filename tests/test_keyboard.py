"""Keyboard control with a simulated robot. Nothing real is moved or read."""
import math
import threading
import time
import types
import unittest

import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm import tilt
from jetauto_panel.drive.keyboard_mode import SPEED, KeyboardMode
from jetauto_panel.drive.keyboard_motion import Follow, ramp
from jetauto_panel.panels.keyboard_control.keyboard_control import KeyboardControl

from helpers import IMAGING, fast_clock

FLOOR = geo.FLOOR_Z + 6


setUpModule, tearDownModule = fast_clock(2.0)     # tight checks of the motion


class Drive:
    def __init__(self):
        self.log = []                                   # (time, vx, vy, wz)

    def publish_velocity(self, vx, vy, wz):
        self.log.append((time.monotonic(), vx, vy, wz))

    @property
    def now(self):
        return self.log[-1][1:]


class Arm:
    def __init__(self, start=(500, 500, 500, 500, 500), gripper=200, object_at=None):
        self.pos = {**dict(zip(range(1, 6), map(float, start))), 10: float(gripper)}
        self.object_at, self.blocked, self.sent = object_at, set(), []

    def send_servos(self, duration, targets):
        for i, p in targets:
            self.sent.append((i, p))
            if i == 10 and self.object_at is not None:
                p = min(p, self.object_at)
            if i not in self.blocked:
                self.pos[i] = float(p)

    def query_servo_positions(self, ids, callback):
        reply = types.SimpleNamespace(success=True, state=[
            types.SimpleNamespace(position=[int(round(self.pos[i]))]) for i in ids])
        callback(types.SimpleNamespace(result=lambda: reply))

    def q(self):
        return [self.pos[i] for i in range(1, 6)]

    def tip(self):
        return geo.tip_position(self.q(), geo.pulse_to_opening(self.pos[10]))

    def get_logger(self):
        return types.SimpleNamespace(info=print, error=print, warn=lambda text, **kwargs: None)


class Widget:
    """The joysticks (DriveWidget) or the arm widgets (JointsWidget)."""
    paused, interrupt, targets = False, None, None

    def pause(self):
        self.paused = True

    def resume(self, targets=None):
        self.paused, self.targets = False, targets


class Page:
    """A browser page that has captured the mouse: reports like the JavaScript does."""

    def __init__(self, mode, run='a'):
        self.mode, self.run, self.keys, self.x, self.y = mode, run, set(), 0.0, 0.0
        self.taps = {}
        self.choice = {'n': 0}
        self.connected = True
        self.done = threading.Event()
        self.send()
        threading.Thread(target=self.beat, daemon=True).start()

    def send(self):
        if self.connected:
            self.mode.report({'run': self.run, 'keys': sorted(self.keys), 'taps': dict(self.taps), 'x': self.x, 'y': self.y,
                              'choice': dict(self.choice)})

    def beat(self):
        while not self.done.wait(0.1):
            self.send()

    def hold(self, *keys, seconds=0.0):
        for key in set(keys) - self.keys:            # a press is counted, as in the browser
            self.taps[key] = self.taps.get(key, 0) + 1
        self.keys = set(keys)
        self.send()
        time.sleep(seconds)

    def choose(self, action, **spot):
        self.keys = set()
        self.choice = {'n': self.choice['n'] + 1, 'action': action, 'w': 640, 'h': 400, **spot}
        self.send()

    def tap(self, key):
        """Pressed and released before anything was sent: only the count shows it."""
        self.taps[key] = self.taps.get(key, 0) + 1
        self.send()

    def mouse(self, dx=0, dy=0, seconds=0.0):
        end = time.monotonic() + seconds
        while True:
            self.x, self.y = self.x + dx, self.y + dy
            self.send()
            if time.monotonic() >= end:
                return
            time.sleep(0.1)


class Motion(unittest.TestCase):
    def test_one_second_up_and_three_tenths_down(self):
        v, t = 0.0, 0.0
        while v < 0.4 - 1e-9:
            v, t = ramp(v, 0.4, 0.4, 0.05), t + 0.05
        self.assertAlmostEqual(t, 1.0, 2)
        t = 0.0
        while v:
            v, t = ramp(v, 0.0, 0.4, 0.05), t + 0.05
        self.assertAlmostEqual(t, 0.3, 2)

    def test_reversing_brakes_first(self):
        v, seen = 0.4, []
        for _ in range(8):
            v = ramp(v, -0.4, 0.4, 0.05)
            seen.append(round(v, 3))
        self.assertEqual(seen[5], 0.0)
        self.assertAlmostEqual(seen[6], -0.02)

    def test_follow_moves_exactly_the_angle(self):
        for amount in (0.001, 0.05, 0.4, -0.6):
            f, total, fastest = Follow(1.0, 1.0), 0.0, 0.0
            f.add(amount)
            for _ in range(100):
                moved = f.step(0.05)
                total, fastest = total + moved, max(fastest, abs(moved))
            self.assertAlmostEqual(total, amount, 3)
            self.assertLessEqual(fastest, 0.05 + 1e-9)


    def test_wheels_start_at_a_speed_that_moves_them(self):
        for amount in (0.03, 0.1, 0.4, -0.6):
            f, total, speeds = Follow(1.0, 1.0, 0.28), 0.0, []
            f.add(amount)
            for _ in range(100):
                total += f.step(0.05)
                speeds.append(abs(f.speed))
            self.assertGreaterEqual(speeds[0], 0.28)
            self.assertFalse([v for v in speeds if 0 < v < 0.28 - 1e-9])
            self.assertEqual(speeds[-1], 0.0)
            self.assertAlmostEqual(total, amount, delta=0.28 * 0.05)
            self.assertAlmostEqual(total + f.pending, amount, 6)            # the rest is not lost
            self.assertLessEqual(max(speeds), 1.0)

    def test_small_turns_add_up(self):
        f, total = Follow(1.0, 1.0, 0.28), 0.0
        for _ in range(40):
            f.add(0.005)
            total += f.step(0.05)
        self.assertAlmostEqual(total, 0.2, delta=0.03)

    def test_turning_back(self):
        f = Follow(1.0, 1.0, 0.28)
        f.add(0.5)
        for _ in range(6):
            f.step(0.05)
        f.clear()
        f.add(-0.3)
        for _ in range(100):
            f.step(0.05)
        self.assertEqual(f.speed, 0.0)
        self.assertLess(abs(f.pending), 0.028)


class Way(unittest.TestCase):
    way = tilt.Way(FLOOR)

    def test_all_the_way_without_touching_anything(self):
        for opening in (0, 20, 40, 57):
            for degrees in np.linspace(self.way.lowest, self.way.highest, 120):
                q = [500, *self.way.pose(degrees, opening), 500]
                self.assertTrue(tilt.allowed(q, q, opening, FLOOR), (opening, degrees))
                self.assertAlmostEqual(tilt.elevation(q), degrees, delta=1.5)

    def test_reaches_from_straight_down_to_straight_up(self):
        self.assertLess(self.way.lowest, -85)
        self.assertGreater(self.way.highest, 180)                 # backwards, upside down

    def test_looking_back_the_camera_is_behind_and_high(self):
        for degrees in np.linspace(90, self.way.highest, 30):
            q = [500, *self.way.pose(degrees, 0), 500]
            self.assertGreater(min(geo.camera_pose(q)[2, 3], geo.tip_position(q, 57)[2]), 250)    # chassis ends at 208
        back = geo.camera_pose([500, *self.way.pose(180, 0), 500])
        self.assertLess(back[0, 2], -0.9)                         # looks backwards
        self.assertGreater(back[2, 1], 0.9)                       # the bottom of the picture points up: upside down

    def test_fingertips_touch_the_floor(self):
        for opening in (0, 30, 57):
            tip = geo.tip_position([500, *self.way.pose(self.way.lowest, opening), 500], opening)
            self.assertAlmostEqual(tip[2], FLOOR + tilt.CLEARANCE, delta=1.5)
            self.assertAlmostEqual(tip[0], tilt.REACH, delta=3)


class Mode(unittest.TestCase):
    def make(self, arm=None, **kwargs):
        self.drive, self.arm, self.sticks, self.joints = Drive(), arm or Arm(), Widget(), Widget()
        self.lock, self.manual = threading.Lock(), []
        self.mode = KeyboardMode(self.drive, self.sticks, self.arm, self.joints, arm_lock=self.lock,
                                 floor_z=lambda: FLOOR, on_manual=self.manual.append, **kwargs)
        self.states = []
        self.mode.listeners.append(lambda *s: self.states.append(s[:3]))
        self.addCleanup(self.mode.stop)
        return self.mode

    def page(self, run='a'):
        page = Page(self.mode, run)
        self.addCleanup(page.done.set)
        end = time.monotonic() + 3
        while self.mode.active and self.mode.own_arm and self.mode.q is None and time.monotonic() < end:
            time.sleep(0.02)
        return page

    def test_drive_with_ramps(self):
        self.make()
        page = self.page()
        self.assertTrue(self.sticks.paused and self.joints.paused and self.lock.locked())
        t0 = time.monotonic()
        page.hold('KeyW', seconds=0.5)
        self.assertAlmostEqual(self.drive.now[0], SPEED / 2, delta=0.05)
        time.sleep(0.8)
        self.assertAlmostEqual(self.drive.now[0], SPEED)
        self.assertGreater(time.monotonic() - t0, 1.0)
        page.hold(seconds=0.8)
        self.assertEqual(self.drive.now, (0, 0, 0))
        page.hold('KeyA', 'KeyW', seconds=1.2)
        self.assertAlmostEqual(math.hypot(*self.drive.now[:2]), SPEED, 3)
        self.assertGreater(self.drive.now[1], 0)                  # left

    def test_tapping_gives_a_steady_speed(self):
        self.make()
        page = self.page()
        page.done.set()                                   # this test reports by itself, as a browser that averages

        def report(share, keys=(), taps=0, seconds=0.0):
            end = time.monotonic() + seconds
            while True:
                self.mode.report({'run': 'a', 'keys': list(keys), 'taps': {'KeyW': taps}, 'drive': share})
                if time.monotonic() >= end:
                    return
                time.sleep(0.05)
        report({'KeyW': 0.5}, taps=3, seconds=1.0)        # released just now, pressed half of the time
        self.assertAlmostEqual(self.drive.now[0], SPEED / 2)
        report({}, seconds=0.8)
        self.assertEqual(self.drive.now, (0, 0, 0))
        report({'KeyW': 1.0}, ['KeyW'], 4, seconds=1.3)
        self.assertAlmostEqual(self.drive.now[0], SPEED)
        report({'KeyW': 1.0}, ['KeyW', 'Space'], 4, seconds=0.8)
        report({'KeyW': 0.6}, taps=4, seconds=0.4)        # what was held before Space stays without effect
        self.assertEqual(self.drive.now, (0, 0, 0))
        report({'KeyW': 0.3}, ['KeyW'], 5, seconds=0.4)   # a new press counts
        self.assertGreater(self.drive.now[0], 0)

    def test_braking_takes_half_a_second(self):
        v, t = 0.27, 0.0
        while v:
            v, t = ramp(v, 0.0, 0.27, 0.05, 0.5), t + 0.05
        self.assertAlmostEqual(t, 0.5, delta=0.06)

    def test_nothing_moves_without_input(self):
        self.make(Arm(start=IMAGING))
        self.page()
        time.sleep(0.4)
        self.assertEqual(self.arm.sent, [])
        self.assertEqual(self.drive.now, (0, 0, 0))

    def test_lost_connection_stops_and_needs_a_new_key_press(self):
        self.make()
        page = self.page()
        page.hold('KeyW', seconds=0.8)
        page.connected = False
        time.sleep(1.1)                           # 0.3 s until it counts as silent, 0.5 s to brake
        self.assertEqual(self.drive.now, (0, 0, 0))
        page.connected = True
        time.sleep(0.4)
        self.assertEqual(self.drive.now, (0, 0, 0))               # still held: does not count
        page.hold(seconds=0.2)
        page.hold('KeyW', seconds=0.4)
        self.assertGreater(self.drive.now[0], 0)

    def test_silence_ends_the_mode(self):
        self.make()
        page = self.page()
        page.hold('KeyW', seconds=0.3)
        page.connected = False
        time.sleep(2.6)
        self.assertFalse(self.mode.active or self.sticks.paused or self.joints.paused or self.lock.locked())
        self.assertIn('no connection', self.states[-1][2])
        page.connected = True
        time.sleep(0.3)
        self.assertFalse(self.mode.active)                        # the same capture does not come back

    def test_every_way_out(self):
        self.make()
        for number, way in enumerate((lambda: self.mode.report({'run': str(number), 'end': True}),
                                      self.mode.stop, lambda: self.sticks.interrupt(),
                                      lambda: self.joints.interrupt())):
            page = self.page(str(number))
            page.hold('KeyW', seconds=0.3)
            way()
            page.done.set()
            time.sleep(0.6)
            self.assertFalse(self.mode.active, number)
            self.assertEqual(self.drive.now, (0, 0, 0))
            self.assertFalse(self.sticks.paused or self.joints.paused or self.lock.locked())

    def test_space_stops_what_is_held(self):
        self.make()
        page = self.page()
        page.hold('KeyW', 'KeyQ', seconds=0.6)
        page.hold('KeyW', 'KeyQ', 'Space', seconds=0.5)
        turned = self.arm.pos[1]
        self.assertEqual(self.drive.now, (0, 0, 0))
        page.hold('KeyW', 'KeyQ', seconds=0.4)
        self.assertEqual((self.drive.now, self.arm.pos[1]), ((0, 0, 0), turned))

    def test_a_closing_page_does_not_end_the_control(self):
        self.make()

        def closing(*state):                  # its page removes it while the loop is writing to it
            if closing in self.mode.listeners:
                self.mode.listeners.remove(closing)
            raise RuntimeError('document is gone')
        self.mode.listeners.insert(0, closing)
        page = self.page()
        page.hold('KeyW', seconds=0.5)
        self.assertTrue(self.mode.active)
        self.assertGreater(self.drive.now[0], 0)
        self.assertIn('ACTIVE', self.states[-1][2])

    def test_short_taps_count(self):
        self.make()
        page = self.page()
        page.hold('KeyQ', seconds=0.6)
        page.hold(seconds=0.5)
        page.tap('Digit2')
        time.sleep(3.0)
        self.assertEqual(self.arm.pos[1], 500)
        page.hold('KeyW', seconds=0.6)
        page.tap('Space')
        time.sleep(0.6)
        self.assertEqual(self.drive.now, (0, 0, 0))

    def test_mouse_turns_the_chassis_by_an_angle(self):
        self.make()
        page = self.page()
        page.mouse(dx=100)                        # 15 degrees to the right
        time.sleep(1.2)
        angle = sum(w * (t2 - t) for (t, _, _, w), (t2, *_) in zip(self.drive.log, self.drive.log[1:]))
        self.assertAlmostEqual(math.degrees(angle), -15, delta=2.5)
        self.assertEqual(self.drive.now, (0, 0, 0))

    def test_down_to_the_floor_and_up_again(self):
        self.make(Arm(start=IMAGING))
        page = self.page()
        page.mouse(dy=80, seconds=3.5)            # mouse down
        time.sleep(0.5)
        self.assertAlmostEqual(self.arm.tip()[2], FLOOR + tilt.CLEARANCE, delta=2)
        page.mouse(dy=-80, seconds=7.0)           # up, and on over the head
        time.sleep(0.8)
        self.assertGreater(tilt.elevation(self.arm.q()), 190)
        self.assertIn('upside down', self.mode.state[2])
        page.hold('Digit2', seconds=0.1)
        page.hold(seconds=5.0)
        self.assertAlmostEqual(tilt.elevation(self.arm.q()), 0, delta=1.5)
        self.assertEqual(self.drive.now, (0, 0, 0))

    def test_gripper_at_the_floor_stays_there_while_closing(self):
        self.make()
        page = self.page()
        page.mouse(dy=80, seconds=4.5)
        time.sleep(0.5)
        start, t0 = self.arm.pos[10], time.monotonic()
        page.hold('Close', seconds=0.8)
        self.assertAlmostEqual((self.arm.pos[10] - start) / (time.monotonic() - t0), 300, delta=60)
        page.hold('Close', seconds=1.2)
        page.hold(seconds=0.6)
        self.assertEqual(self.arm.pos[10], geo.GRIPPER_CLOSED)
        self.assertAlmostEqual(self.arm.tip()[2], FLOOR + tilt.CLEARANCE, delta=2.5)
        page.hold('Open', seconds=2.0)
        self.assertEqual(self.arm.pos[10], geo.GRIPPER_OPEN)

    def test_gripper_high_up_does_not_move_the_arm(self):
        self.make(Arm(start=IMAGING))
        page = self.page()
        page.hold('Close', seconds=1.5)
        page.hold(seconds=0.4)
        self.assertEqual({i for i, _ in self.arm.sent}, {10})

    def test_arm_left_at_the_floor_still_gives_way_to_the_fingers(self):
        way = tilt.Way(FLOOR)
        self.make(Arm(start=[500, *way.pose(way.lowest, 57.4), 496]))
        page = self.page()
        page.hold('Close', seconds=2.0)
        page.hold(seconds=0.6)
        self.assertAlmostEqual(self.arm.tip()[2], FLOOR + tilt.CLEARANCE, delta=2.5)

    def test_gripper_does_not_squeeze_without_end(self):
        self.make(Arm(object_at=450))
        page = self.page()
        page.hold('Close', seconds=2.0)
        self.assertEqual(max(p for i, p in self.arm.sent if i == 10), 450 + KeyboardMode.SQUEEZE)
        self.mode.stop()
        self.assertEqual(self.manual, [True])
        self.assertEqual(self.joints.targets[10], 540)

    def test_q_e_and_2(self):
        self.make()
        page = self.page()
        page.hold('KeyQ', seconds=1.2)
        self.assertGreater(self.arm.pos[1], 650)                  # left
        page.hold('KeyE', seconds=0.3)
        page.hold('Digit2', seconds=0.1)
        page.hold(seconds=3.0)
        self.assertEqual(self.arm.pos[1], 500)
        self.assertAlmostEqual(tilt.elevation(self.arm.q()), 0, delta=1.5)

    def test_servo_2_stuck_stops_the_way_down(self):
        self.make()
        self.arm.blocked = {2}
        page = self.page()
        page.mouse(dy=80, seconds=4.5)
        time.sleep(0.3)
        self.assertIn('SERVO 2', self.mode.state[2])
        self.assertLessEqual(abs(self.mode.sent[1] - self.arm.pos[2]), KeyboardMode.LEAD + 1)     # no hard pushing
        page.mouse(dy=-80, seconds=2.0)
        self.assertGreater(tilt.elevation([500, self.arm.pos[2], self.mode.sent[2], self.mode.sent[3], 500]), -20)

    def test_refused(self):
        self.make(busy_driving=lambda: True)
        Page(self.mode).done.set()
        self.assertFalse(self.mode.active)
        self.assertIn('drives by itself', self.states[-1][2])
        self.make()
        self.lock.acquire()
        Page(self.mode).done.set()
        self.assertFalse(self.mode.active)
        self.assertIn('busy', self.states[-1][2])

    def test_locked_arm_only_drives(self):
        self.make(arm_locked_for_driving=lambda: True)
        self.lock.acquire()
        page = self.page()
        page.hold('KeyW', 'KeyQ', 'Close', seconds=0.4)
        page.mouse(dy=50, seconds=0.3)
        self.assertGreater(self.drive.now[0], 0)
        self.assertEqual(self.arm.sent, [])
        self.mode.stop()
        self.assertTrue(self.lock.locked())                       # still the mapping's
        self.assertIsNone(self.joints.targets)

    def test_second_page_is_refused(self):
        self.make()
        self.page('a')
        self.mode.report({'run': 'b', 'keys': ['KeyW']})
        self.assertEqual(self.mode.run_id, 'a')
        self.assertIn('Another page', self.states[-1][2])


class LateLoop(unittest.TestCase):
    make, page = Mode.make, Mode.page

    def late(self, seconds):
        """The robot drives, then one cycle of the loop takes so long."""
        self.make()
        page = self.page()
        page.hold('KeyW', seconds=1.2)
        self.assertGreater(self.drive.now[0], 0.1)
        drive, waited = self.mode.drive, []

        def slow(*args):
            if not waited:
                waited.append(time.monotonic())
                time.sleep(seconds)
            return drive(*args)
        self.mode.drive = slow
        end = time.monotonic() + seconds + 1.0
        while time.monotonic() < end:
            page.hold('KeyW', seconds=0.05)
        return waited[0]

    def test_a_short_one_stops_the_chassis_and_goes_on(self):
        began = self.late(0.6)
        meanwhile = [v[1] for v in self.drive.log if began + 0.35 < v[0] < began + 0.55]
        self.assertTrue(meanwhile and not any(meanwhile))
        after = [v[1] for v in self.drive.log if v[0] > began + 0.72]
        self.assertLess(after[0], 0.12, 'speeds up from zero')
        self.assertGreater(after[-1], 0.1)
        self.assertTrue(self.mode.driving_by_hand)
        self.mode.stop('test')

    def test_a_long_one_ends_it(self):
        self.late(2.4)
        self.assertFalse(self.mode.driving_by_hand)
        self.assertIn('stalled', self.states[-1][2])
        self.assertFalse(any(self.drive.now))


class Job:
    """An action from the menu, ends when the test says so."""

    def __init__(self, name, size):
        self.name, self.size = name, size
        self.done, self.aborted, self.taken = False, False, False

    def running(self):
        return not (self.done or self.aborted)

    def text(self):
        return 'working'

    def abort(self):
        self.aborted = True

    def result(self):
        return '' if self.aborted else 'all done'

    def taken_over(self):
        return self.taken


class Menu(unittest.TestCase):
    make, page = Mode.make, Mode.page

    def start(self, arm=None, **kwargs):
        self.jobs = []
        self.looks = False

        def actions(name, size, spot):
            self.jobs.append(Job(name, size))
            self.jobs[-1].spot = spot
            self.assertFalse(self.lock.locked(), 'the arm is free for the action')
            self.assertFalse(self.sticks.paused or self.joints.paused)
            self.assertEqual(self.drive.now, (0, 0, 0))
            return self.jobs[-1]
        self.make(arm, actions=actions, looking=lambda: self.looks,
                  stop_looking=lambda: setattr(self, 'looks', False), **kwargs)
        return self.page()

    def choose(self, page, name='Grip Object'):
        jobs = len(self.jobs)
        page.choose(name)
        end = time.monotonic() + 3
        while len(self.jobs) == jobs and time.monotonic() < end:
            time.sleep(0.02)
        return self.jobs[-1]

    def back(self):
        end = time.monotonic() + 3
        while (self.mode.handover or self.mode.q is None and self.mode.own_arm) and time.monotonic() < end:
            time.sleep(0.02)
        time.sleep(0.3)

    def test_control_comes_back_when_the_action_is_done(self):
        page = self.start()
        page.hold('KeyW', seconds=0.5)
        page.mouse(dx=50)
        job = self.choose(page)
        self.assertEqual((job.name, job.size), ('Grip Object', (640, 400)))
        self.assertTrue(self.mode.active)
        page.mouse(dx=300, dy=200, seconds=0.3)          # ignored while it runs
        self.assertFalse(job.aborted)
        self.assertIn('GRIP OBJECT', self.mode.state[2])
        sent = len(self.arm.sent)
        job.done = True
        self.back()
        self.assertTrue(self.mode.driving_by_hand and self.lock.locked() and self.joints.paused)
        self.assertIn('all done', self.mode.state[2])
        self.assertEqual(self.drive.now, (0, 0, 0))
        self.assertEqual(len(self.arm.sent), sent)
        page.hold('KeyW', seconds=0.5)
        self.assertGreater(self.drive.now[0], 0)
        page.hold(seconds=0.5)
        self.assertEqual(len(self.jobs), 1)              # the same choice does not count twice
        self.choose(page, 'Move Here').done = True

    def test_the_action_is_at_the_crosshair(self):
        page = self.start()
        for spot, expected in (({}, (320, 200)), ({'u': 100, 'v': 350}, (100, 350)), ({'u': -5, 'v': 900}, (0, 399))):
            jobs = len(self.jobs)
            page.choose('Move Here', **spot)
            end = time.monotonic() + 3
            while len(self.jobs) == jobs and time.monotonic() < end:
                time.sleep(0.02)
            self.assertEqual(self.jobs[-1].spot, expected)
            self.jobs[-1].done = True
            self.back()

    def test_a_drive_key_or_click_stops_the_action(self):
        page = self.start()
        for key in ('KeyW', 'Click', 'Space'):
            job = self.choose(page)
            page.tap('Digit2')
            time.sleep(0.2)
            self.assertFalse(job.aborted)
            if key == 'Click':
                page.tap(key)
            else:
                page.hold(key)
            self.back()
            self.assertTrue(job.aborted, key)
            self.assertTrue(self.mode.driving_by_hand)
            self.assertIn('stopped by you', self.mode.state[2])
            self.assertEqual(self.drive.now, (0, 0, 0))  # the key that stopped it does not drive
            page.hold(seconds=0.2)

    def test_stop_and_lost_browser_end_everything(self):
        for number, way in enumerate(('stop', 'end', 'silent', 'joystick')):
            page = self.start()
            job = self.choose(page)
            if way == 'stop':
                self.mode.stop()
            elif way == 'end':
                page.done.set()
                self.mode.report({'run': page.run, 'end': True})
            elif way == 'silent':
                page.connected = False
                time.sleep(2.4)
            else:
                job.taken = job.done = True
            time.sleep(0.6)
            self.assertTrue(job.aborted or way == 'joystick', way)
            self.assertFalse(self.mode.active or self.lock.locked() or self.sticks.paused, way)
            self.assertIn('ended', self.states[-1][2])
            page.done.set()

    def test_a_grip_action_of_its_own_does_not_end_the_hand_over(self):
        page = self.start()
        job = self.choose(page)
        self.mode.end_manual()                  # GripWidget.run calls this for every grip action
        time.sleep(0.3)
        self.assertFalse(job.aborted)
        job.done = True
        self.back()
        self.assertTrue(self.mode.driving_by_hand)

    def test_look_here_keeps_the_arm_until_it_gets_input(self):
        for way in ('KeyQ', 'mouse'):
            page = self.start()
            job = self.choose(page, 'Look Here')
            self.looks = job.done = True
            self.back()
            self.assertFalse(self.lock.locked() or self.joints.paused)
            page.hold('KeyW', seconds=0.5)
            page.mouse(dx=40, dy=10)                  # a little jitter does not count
            page.hold(seconds=0.5)
            self.assertTrue(self.looks)
            self.assertEqual(self.arm.sent, [])
            self.assertIn('keeps looking', self.mode.state[2])
            if way == 'mouse':
                page.mouse(dy=-100)
            else:
                page.hold(way, seconds=0.5)
            time.sleep(0.5)
            self.assertFalse(self.looks)
            self.assertTrue(self.lock.locked() and self.joints.paused)
            if way == 'KeyQ':
                self.assertGreater(self.arm.pos[1], 500)
            self.mode.stop()
            page.done.set()
            self.arm.sent.clear()


class Component(unittest.TestCase):
    def test_state_for_the_browser(self):
        view = KeyboardControl()
        view.show('a', True, 'x')
        self.assertEqual(view.state, '{"run": "a", "active": true, "text": "x", "busy": false}')


if __name__ == '__main__':
    unittest.main()
