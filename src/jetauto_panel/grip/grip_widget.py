#!/usr/bin/env python3
# encoding: utf-8
"""Grips objects: one image at the imaging position, then the arm moves blindly by calculation.

The camera does not see the gripper and has no depth readings close to an object. So everything is planned from
one image (grip/plan.py), and while moving only the positions reported by the servos are used: to correct the
sagging of the arm, to notice that it is blocked, and to check if something is between the fingers.
"""
import contextlib
import json
import math
import os
import threading
import time

import cv2
import numpy as np
import panel as pn
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.profile import Limits, profile
from jetauto_panel.grip.plan import plan_grip, safe_way, to_base
from jetauto_panel.paths import GRIP_CONFIG

CONFIG_FILE = str(GRIP_CONFIG)
ARM = (1, 2, 3, 4, 5)
GRIPPER = 10


class Stopped(Exception):
    pass


class MotionError(Exception):
    pass


class Refused(Exception):
    """Nothing was moved."""


class Timing:
    """How long the parts of an action took: name -> [number, total seconds, longest]. Thread safe enough: one action at a time."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.stats = {}
        self.notes = []
        self.started = time.monotonic()

    def add(self, name, seconds):
        entry = self.stats.setdefault(name, [0, 0.0, 0.0])
        entry[0] += 1
        entry[1] += seconds
        entry[2] = max(entry[2], seconds)

    @contextlib.contextmanager
    def measure(self, name):
        started = time.monotonic()
        try:
            yield
        finally:
            self.add(name, time.monotonic() - started)

    def text(self):
        """One line per kind of part. Servo reads are also inside the settling and closing."""
        lines = [f'{time.monotonic() - self.started:.1f} s in all']
        for name, (n, total, longest) in self.stats.items():
            lines.append(f'{name}: {total:.2f} s' + (f' ({n}x, {total / n * 1000:.0f} ms each, longest '
                                                     f'{longest * 1000:.0f} ms)' if n > 1 else ''))
        return '\n'.join(lines + self.notes)


class ArmMover:
    """Moves the servos in short pieces, so that a stop takes effect within a fraction of a second."""
    PERIOD = 0.05          # s between two commands of the arm, each lasts as long
    FREE = Limits(v_max=300.0, a_max=900.0, j_max=6000.0)      # free moves (steps per second, per second², per second³)
    NEAR = Limits(v_max=300.0, a_max=900.0, j_max=5000.0, v_land=60.0)    # down to an object and up: the shoulder
                                                                           # carries the most there, slow end
    SPEED_GRIPPER = 1500.0   # the fingers are light: opening, and closing until shortly before the object
    SPEED_CLOSING = 750.0    # the last part of closing, where the fingers touch the object (75 steps per piece)
    PIECE = 0.1            # s
    BLOCKED = 14.0         # a servo that stays this far behind is blocked
    STOPPED = 130.0        # gripper: this far behind its command while closing = something stops it
    SQUEEZE = 90.0         # gripper: command this much further than where the fingers were stopped
    MAX_SAG = 12.0         # largest correction for a servo that does not quite reach its position

    def __init__(self, arm_node):
        self.node = arm_node
        self.stop_event = threading.Event()
        self.sag = np.zeros(5)             # added to the commands of the servos 1 - 5
        self.arm = None                    # last commanded positions, without the sag correction
        self.gripper = None
        self.hold = None                   # gripper command that keeps squeezing an object
        self.started = False               # the positions above are valid for the current action
        self.timing = Timing()

    def read(self, ids=ARM):
        """Real servo positions."""
        with self.timing.measure('servo read' if ids == ARM else 'gripper read'):
            return self._read(ids)

    def _read(self, ids):
        for _ in range(4):
            done, futures = threading.Event(), []
            self.node.query_servo_positions(ids, lambda f: (futures.append(f), done.set()))
            if done.wait(1.0):
                response = futures[0].result()
                if response and response.success and len(response.state) == len(ids) and \
                        all(s.position for s in response.state):
                    return np.array([float(s.position[0]) for s in response.state])
            self.check_stop()
            time.sleep(0.1)
        raise MotionError('The servos do not report their positions')

    def check_stop(self):
        if self.stop_event.is_set():
            raise Stopped()

    def wait(self, seconds, why=None):
        """why: what for, summed up in the timing line. Without: part of a movement."""
        started = time.monotonic()
        stopped = self.stop_event.wait(seconds)
        if why:
            self.timing.add(f'waiting for {why}', time.monotonic() - started)
        if stopped:
            raise Stopped()

    def start(self):
        """Has to be called before moving: someone else may have moved the arm."""
        real = self.read()
        if self.arm is None or np.abs(self.arm - real).max() > self.BLOCKED:
            self.arm, self.sag = real, np.zeros(5)
        # An object keeps the fingers away from the commanded position, that must stay the command
        self.gripper = float(self.read((GRIPPER,))[0]) if self.hold is None else self.hold
        self.started = True

    def _send(self, q, duration):
        pulses = [int(round(v)) for v in np.clip(q + self.sag, 0, 1000)]
        self.node.send_servos(duration, tuple(zip(ARM, pulses)))
        self.arm = np.array(q, float)

    def _pieces(self, distance, speed):
        """The gripper: shares 0..1 of its way, one for each piece (0.1 s) of the move."""
        n = max(1, math.ceil(distance / speed / 0.1))
        for i in range(1, n + 1):
            self.check_stop()
            yield (1 - math.cos(math.pi * i / n)) / 2
            self.wait(0.1)

    def move(self, q, limits=None):
        self.move_path([q], limits)

    def move_path(self, waypoints, limits=None):
        """The arm through the waypoints in one smooth motion (arm/profile.py), without stopping at them."""
        self._play(profile([self.arm] + [np.asarray(w, float) for w in waypoints], limits or self.FREE, self.PERIOD))

    def _play(self, points):
        with self.timing.measure('arm moves'):
            begin = time.monotonic()
            for p in points[1:]:
                self.check_stop()
                self.wait(max(0.0, begin + p.t - self.PERIOD - time.monotonic()))
                self._send(p.q, self.PERIOD)
            self.wait(self.PERIOD)

    SETTLE_FIRST = 0.15    # s after the last command, before the arm is looked at
    SETTLE_POLL = 0.08     # s between two looks, while it still moves

    def settle(self, tolerance=1.5, correct=True):
        """Waits until the arm stands still and corrects what the servos are off by.

        Looks as soon as the last command is over and returns if the arm is within `tolerance` of where it was sent.
        If it is not and two looks in a row show the same, it is not moving any more but sags (or is blocked): with
        `correct` the command is corrected by a soft move, otherwise (or if it stays off) it is blocked.
        """
        with self.timing.measure('settling'):
            previous, corrections = None, 0
            self.wait(self.SETTLE_FIRST, 'the arm to stand still')
            for _ in range(12):
                real = self.read()
                off = self.arm - real
                if previous is None:
                    self.timing.notes[:] = [f'servo 2 behind its command after the move: {off[1]:.0f} steps']
                if np.abs(off).max() <= tolerance:
                    return
                still = previous is not None and np.abs(real - previous).max() <= 1.5
                previous = real
                if not still:
                    self.wait(self.SETTLE_POLL, 'the arm to stand still')
                    continue
                if (corrections >= 1 or not correct) and np.abs(off).max() > self.BLOCKED:
                    worst = int(np.abs(off).argmax())
                    raise MotionError(f'Servo {worst + 1} is blocked: sent {self.arm[worst] + self.sag[worst]:.0f}, '
                                      f'reads {real[worst]:.0f}')
                if corrections >= 3 or not correct:
                    return
                self.sag = np.clip(self.sag + off, -self.MAX_SAG, self.MAX_SAG)
                # to the corrected command, softly
                self._play(profile([self.arm - np.clip(off, -self.MAX_SAG, self.MAX_SAG), self.arm],
                                   Limits(v_max=80.0, a_max=300.0, j_max=2000.0, v_land=40.0, land=10.0), self.PERIOD))
                corrections += 1
                previous = None
                self.wait(0.1, 'the arm to stand still')

    def move_gripper(self, pulse, speed=SPEED_GRIPPER):
        start = self.gripper
        for share in self._pieces(abs(pulse - start), speed):
            self.gripper = start + (pulse - start) * share
            self.node.send_servos(self.PIECE, ((GRIPPER, int(round(self.gripper))),))

    def gripper_arrives(self):
        """After a fast move: waits until the fingers are where they were sent, or do not move any more (an object).

        Otherwise the fingers would still be behind their command, which looks like an object stopping them."""
        at = None
        for _ in range(8):
            before, at = at, self.read((GRIPPER,))[0]
            if abs(self.gripper - at) <= 20 or (before is not None and abs(at - before) <= 2):
                return
            self.wait(0.05, 'the fingers to arrive')

    FAST_UNTIL = 80.0      # gripper: closes quickly until this far (steps) before the place where the object should be

    def close_gripper(self, closed, expected=None):
        """Closes until the fingers are stopped, at most to `closed`. Returns (stopped at, command).

        expected: the pulse at which the object should stop the fingers. Until a little before that, the gripper
        closes in one go, then in small steps with a look at the fingers after each.
        """
        with self.timing.measure('closing'):
            if expected is not None and self.gripper < expected - self.FAST_UNTIL:
                self.move_gripper(min(closed, expected - self.FAST_UNTIL))
                self.gripper_arrives()
            while True:
                self.move_gripper(min(closed, self.gripper + 75), speed=self.SPEED_CLOSING)
                at = self.read((GRIPPER,))[0]
                if self.gripper >= closed or self.gripper - at > self.STOPPED:
                    break
            # Wait until the fingers do not move any more
            for i in range(25):
                self.wait(0.06 if i == 0 else 0.12, 'the fingers to stop')
                before, at = at, self.read((GRIPPER,))[0]
                if abs(at - before) <= 2:
                    break
            # Keep squeezing, but not with all the servo has: it gets hot
            self.move_gripper(min(closed, at + self.SQUEEZE))
            self.wait(0.1, 'the squeeze')
            return self.read((GRIPPER,))[0], self.gripper

    def commanded(self):
        """{servo: position} since start(), empty if this action has not moved the arm."""
        if not self.started:
            return {}
        return {**dict(zip(ARM, (int(round(v)) for v in self.arm))), GRIPPER: int(round(self.gripper))}


class GripWidget:
    HELD = 10.0            # servo steps the gripper stays behind its command if something is between the fingers
    NUDGE = 2.0            # mm

    def __init__(self, arm_node, joints_widget, config_file=CONFIG_FILE):
        self.node = arm_node
        self.joints = joints_widget
        self.mover = ArmMover(arm_node)
        self.config_file = config_file
        with open(config_file) as f:
            self.config = json.load(f)

        self.busy = threading.Lock()
        self.image_pulses = None       # servo positions at the image
        self.highest_z = None
        self.plans = []
        self.hovering = None           # plan above whose object the gripper stands
        self.held = None               # plan of the object between the fingers
        self.held_opening = 0.0        # mm, measured when gripping
        self.empty_reason = 'nothing has been gripped since the panel was started'
        self.driven = False            # robot has driven since the image
        self.stop_hooks = []           # called before the arm is used or stopped here (e.g. to end "Look Here")

        self.capture_client = arm_node.create_client(Trigger, '/grip_suggestion/capture',
                                                     callback_group=arm_node.cb_group)
        arm_node.create_subscription(Twist, '/controller/cmd_vel', self.cmd_vel_callback, 1)
        self.build_panel()

    def cmd_vel_callback(self, msg):
        if max(abs(msg.linear.x), abs(msg.linear.y), abs(msg.angular.z)) > 1e-3:
            self.driven = True

    # ------------------------------------------------------------------ panel

    def build_panel(self):
        def button(name, action, **kwargs):
            b = pn.widgets.Button(name=name, **kwargs)
            b.on_click(lambda event: self.run(name, action))
            return b

        self.stop_button = pn.widgets.Button(name='STOP arm', button_type='danger', width=310)
        self.stop_button.on_click(lambda event: self.stop())
        self.select = pn.widgets.Select(name='Object', options={}, width=310)
        self.select.param.watch(lambda event: self.draw(), 'value')
        self.status = pn.pane.Str('Start with "Imaging position".', width=640)
        self.timing_text = pn.pane.Str('', width=640, styles={'color': '#666', 'font-size': '12px'})
        self.correction_text = pn.widgets.StaticText(name='Correction', value='')
        self.show_correction()
        self.picture = pn.pane.JPG(None, width=640)
        self.put_angle = pn.widgets.FloatInput(
            name='Put down at angle (°), empty = as gripped', value=None, step=15, width=310,
            description='Direction in which the fingers close, seen from above: 0 = forward / back, '
                        '90 = left / right, counted towards the left. The angle at gripping is shown after "Grip".')
        self.rgb = None
        self.scene = None             # the newest answer of the grip suggestion (folder, grips)

        n = self.NUDGE
        nudges = [button(name, lambda d=d: self.nudge(d), width=75) for name, d in (
            ('forward', (n, 0, 0)), ('back', (-n, 0, 0)), ('left', (0, n, 0)), ('right', (0, -n, 0)),
            ('up', (0, 0, n)), ('down', (0, 0, -n)))]
        self.col = pn.Column(
            pn.Row(button('Imaging position', self.go_imaging, width=150),
                   button('Find grips', self.find_grips, width=150), self.stop_button),
            pn.Row(self.select, button('Go above', self.go_above, width=95),
                   button('Grip', self.grip, width=95, button_type='primary'),
                   button('Put down', self.put_down, width=95)),
            self.put_angle,
            self.status,
            self.timing_text,
            pn.Row(*nudges),
            self.correction_text,
            self.picture)

    def panel(self):
        return self.col

    def say(self, text):
        self.status.object = text
        self.node.get_logger().info(f'Grip: {text}')

    def show_timing(self, name):
        text = self.mover.timing.text()
        self.timing_text.object = f'Time for "{name}": ' + text.replace('\n', ' | ')
        self.node.get_logger().info(f'Grip timing "{name}": ' + text.replace('\n', ', '))

    def show_correction(self):
        x, y, z = self.config['correction_mm']
        self.correction_text.value = f'{x:+.0f} mm forward, {y:+.0f} mm left, {z:+.0f} mm up (saved)'

    def stop(self):
        self.mover.stop_event.set()
        for hook in self.stop_hooks:
            hook()

    def run(self, name, action):
        """Runs a button's action in a thread of its own. Only one at a time."""
        for hook in self.stop_hooks:
            hook()
        if not self.busy.acquire(blocking=False):
            return

        def work():
            self.mover.stop_event.clear()
            self.mover.started = False
            self.mover.timing.reset()
            self.joints.pause()
            try:
                action()
            except Refused as e:
                self.say(f'{e}.')
            except Stopped:
                self.hovering = None
                self.say(f'Stopped during "{name}".')
            except MotionError as e:
                self.hovering = None
                self.say(f'{e}. Stopped during "{name}".')
            except Exception as e:
                self.hovering = None
                self.say(f'Error during "{name}": {e}')
            finally:
                self.show_timing(name)
                try:
                    self.joints.resume(self.mover.commanded())
                finally:
                    self.busy.release()
        threading.Thread(target=work, daemon=True).start()

    # ---------------------------------------------------------------- actions

    def floor_z(self):
        return geo.FLOOR_Z + self.config['correction_mm'][2]

    def travel(self, goal, opening, exact=True):
        way = safe_way(self.mover.arm, goal, self.config['imaging_pose'], opening, self.floor_z())
        if way is None:
            raise MotionError('No free way from here. Lift the arm with the joysticks first')
        self.mover.move_path(way)
        if exact:
            self.mover.settle()
        else:       # only until it stands still, the exact place does not matter
            self.mover.settle(tolerance=self.LOW_OFF, correct=False)

    def go_imaging(self):
        self.hovering = None
        self.say('Moving to the imaging position ...')
        self.mover.start()
        self.travel(self.config['imaging_pose'], geo.pulse_to_opening(self.mover.gripper), exact=False)
        self.say('At the imaging position.')

    # Servo steps from the imaging position that do not matter for an image: the grips are calculated with where the
    # arm really is. Turning (servo 1) and nodding (servo 4) only move what the camera sees by up to 2 - 3 cm
    NEAR_IMAGING = np.array([40.0, 12.0, 12.0, 25.0, 12.0])

    def is_near_imaging(self, pulses):
        return bool((np.abs(np.asarray(pulses, float) - self.config['imaging_pose']) <= self.NEAR_IMAGING).all())

    def arm_waits_near_imaging(self, seconds=1.5):
        """True as soon as the arm stands still near enough to the imaging position to take the image from there."""
        end, at = time.monotonic() + seconds, None
        while time.monotonic() < end:
            before, at = at, self.mover.read()
            if before is not None and np.abs(at - before).max() <= 1:
                return self.is_near_imaging(at)
            self.mover.wait(0.06, 'the arm to stand still')
        return False

    def find_grips(self):
        before = self.mover.read()
        if not self.is_near_imaging(before):
            self.say('The arm is not at the imaging position.')
            return
        self.plans, self.hovering, self.driven = [], None, False
        self.say('Taking an image and looking for grips ...')
        if not self.capture_client.wait_for_service(timeout_sec=3.0):
            raise MotionError('grip/suggestion_node.py is not running')
        done, futures = threading.Event(), []
        asked = time.monotonic()
        self.capture_client.call_async(Trigger.Request()).add_done_callback(
            lambda f: (futures.append(f), done.set()))
        if self.held is None:       # the camera does not see the gripper: opens while the image is analysed
            self.mover.start()
            self.open_gripper()
        if not done.wait(25.0):
            raise MotionError('No answer from the grip suggestion')
        self.mover.timing.add('image and grip suggestion', time.monotonic() - asked)
        self.mover.check_stop()
        reply = futures[0].result()
        if not reply.success:
            raise MotionError(f'Grip suggestion: {reply.message}')
        after = self.mover.read()
        if self.driven or np.abs(after - before).max() > 4:
            raise MotionError('The robot moved while the image was taken')

        scene = json.loads(reply.message)
        self.scene = scene
        self.rgb = cv2.imread(os.path.join(scene['folder'], 'rgb.png'))
        self.fx = scene['fx']
        self.image_pulses = (before + after) / 2
        self.highest_z = None
        if scene['nearest_depth']:
            self.highest_z = float(to_base((0, 0, scene['nearest_depth']), self.image_pulses)[2])

        # For every object the best grip that the arm can reach, otherwise its best one with the reason
        planning = time.monotonic()
        by_object = {}
        for grip in scene['grips']:
            self.mover.check_stop()
            known = by_object.get(grip['object_index'])
            if known is None or known.problem:
                plan = self.plan(grip, hint=False)
                if known is None or not plan.problem:
                    by_object[grip['object_index']] = plan
        # Only what stays unreachable gets the (slow) hint in which direction to drive
        plans = [self.plan(p.grip) if p.hint_missing else p
                 for p in by_object.values()]
        plans.sort(key=lambda p: bool(p.problem))   # keeps the ranking
        options = {}
        for i, p in enumerate(plans):
            text = p.problem or f'{p.grip["rating"]}, tilt {p.tilt:.0f}°'
            options[f'{i + 1}: {p.grip["width"]:.0f} mm, {text}'] = i
        self.mover.timing.add('planning', time.monotonic() - planning)
        self.plans = plans
        self.select.options = options
        if plans:
            self.select.value = 0
        self.draw()
        possible = sum(not p.problem for p in plans)
        self.say(f'{len(plans)} objects, {possible} can be gripped from here.')

    def plan(self, grip, hint=True):
        return plan_grip(grip, self.image_pulses, self.config['correction_mm'], self.highest_z, hint=hint)

    def selected(self):
        if not self.plans or self.select.value is None:
            raise Refused('Press "Find grips" first')
        if self.driven:
            raise Refused('The robot has driven since the image. Take a new one')
        plan = self.plans[self.select.value]
        if plan.problem:
            raise Refused(f'Object {self.select.value + 1}: {plan.problem}')
        return plan

    def let_go(self, reason):
        """Nothing is held any more."""
        self.held, self.mover.hold, self.empty_reason = None, None, reason

    def is_holding(self):
        if self.held is not None:
            at = self.mover.read((GRIPPER,))[0]
            opening = geo.pulse_to_opening(at)
            if opening > self.held_opening + 6:     # with the slider meanwhile
                self.let_go(f'the gripper was opened, from {self.held_opening:.0f} mm when gripping '
                            f'to {opening:.0f} mm now')
                self.mover.gripper = float(at)
        return self.held is not None

    def go_above(self):
        plan = self.selected()
        self.mover.start()
        if self.is_holding():
            raise Refused('There is an object in the gripper, put it down first')
        self.move_above(plan)
        direction = ''
        if plan.tilt:
            direction = (f'\nThe gripper is tilted by {abs(plan.tilt):.0f}° and goes down along its own direction: '
                         'look where the fingers point to, not straight down.')
        # The fingertips swing forward while closing, so now they are further up than planned for the grip
        back = geo.tip_offset(plan.grip['width'])[0] - \
            geo.tip_offset(geo.pulse_to_opening(geo.GRIPPER_OPEN))[0]
        height = plan.hover_height + back * math.cos(math.radians(plan.tilt))
        self.say(f'Fingertips should be about {height:.0f} mm above the object, centered on the line in '
                 f'the picture.{direction}\nIf not, correct with the buttons below.')

    def move_above(self, plan):
        self.say('Moving above the object ...')
        self.hovering = None
        if self.held is None:
            self.open_gripper()      # while the arm stands still: opening needs current, the shoulder has enough to do
        self.travel(plan.path[0], plan.grip['width'])
        self.hovering = plan

    def open_gripper(self):
        """Completely, so that the fingers pass the object even if the arm is not accurate."""
        if abs(self.mover.gripper - geo.GRIPPER_OPEN) > 15:      # the real position is a few steps off the command
            self.mover.move_gripper(geo.GRIPPER_OPEN)
            self.mover.wait(0.3, 'the gripper to open')
        opening = geo.pulse_to_opening(self.mover.read((GRIPPER,))[0])
        if opening < 50:
            raise MotionError(f'The gripper opened only {opening:.0f} mm')

    def is_above(self, plan):
        return self.hovering is plan and np.abs(self.mover.arm - plan.path[0]).max() < 3

    def grip(self):
        plan = self.selected()
        self.mover.start()
        if self.is_holding():
            raise Refused('There is an object in the gripper, put it down first')
        self.hovering = None
        self.open_gripper()     # while the arm stands still; may also have been changed with the slider since
        self.say('Going down ...')
        above, grip = plan.path
        if self.is_above(plan):
            way = [grip]
        else:
            way = safe_way(self.mover.arm, above, self.config['imaging_pose'], plan.grip['width'], self.floor_z())
            if way is None:
                raise MotionError('No free way from here. Lift the arm with the joysticks first')
            way = way + [grip]
        try:
            if self.corner_is_free(way, plan):
                self.mover.move_path(way, self.mover.NEAR)      # above the object and down without stopping
            else:
                self.travel(above, plan.grip['width'])
                self.mover.move_path([grip], self.mover.NEAR)
            self.mover.settle(tolerance=self.LOW_OFF, correct=False)
        except MotionError as e:
            self.mover.move(above, self.mover.NEAR)
            raise MotionError(f'{e} on the way down, went back up')

        self.say('Closing ...')
        at, command = self.mover.close_gripper(plan.close_pulse, geo.opening_to_pulse(plan.grip['width']))
        opening, wanted = geo.pulse_to_opening(at), geo.pulse_to_opening(command)
        expected = f'{plan.grip["width"]:.0f} mm'
        if command - at <= self.HELD:
            reason = (f'the fingers closed without resistance to {opening:.0f} mm (servo at {at:.0f}, commanded '
                      f'{command:.0f}), the object should have stopped them at {expected}')
            if plan.grip['width'] < wanted + 2:
                reason += f'. But they only close to {wanted:.0f} mm here, so a thing this thin cannot be noticed'
            self.let_go(reason)
            self.mover.move_gripper(geo.GRIPPER_OPEN)
            self.go_up(plan, settle=False)
            self.say(f'Nothing between the fingers: {reason}.')
            return
        self.held, self.held_opening, self.mover.hold = plan, opening, command
        self.say(f'Something stops the fingers at {opening:.0f} mm (expected {expected}). Lifting ...')
        self.go_up(plan, settle=False)
        at = self.mover.read((GRIPPER,))[0]
        after = geo.pulse_to_opening(at)
        if command - at <= self.HELD:
            self.let_go(f'the object slipped out while lifting: the fingers closed from {opening:.0f} mm '
                        f'to {after:.0f} mm, without resistance')
            self.say(f'Nothing in the gripper, {self.empty_reason}.')
        else:
            self.say(f'Holding the object, the fingers are {after:.0f} mm apart (expected {expected}), '
                     f'gripped at {plan.closing_deg:.0f}°.')

    LOW_OFF = 8.0          # servo steps the arm may stay below its command when lowered (it carries the load)

    def corner_is_free(self, way, plan):
        """The smooth path cuts the corner above the object: is that part free of the floor and the robot?"""
        if len(way) < 2:
            return True
        above = np.asarray(way[-2], float)
        reach = geo.tip_offset(plan.grip['width'])[0]
        points = profile([self.mover.arm] + [np.asarray(w, float) for w in way], self.mover.NEAR, self.mover.PERIOD)
        return not any(geo.collision(p.q, reach, self.floor_z(), 3.0, 3.0) for p in points
                       if np.abs(p.q - above).max() <= 2 * self.mover.NEAR.blend)

    def go_down(self, plan):
        self.say('Going down ...')
        above, grip = plan.path
        try:
            self.mover.move(grip, self.mover.NEAR)
            self.mover.settle(tolerance=self.LOW_OFF, correct=False)
        except MotionError as e:
            self.mover.move(above, self.mover.NEAR)
            raise MotionError(f'{e} on the way down, went back up')

    def go_up(self, plan, settle=True):
        self.mover.move(plan.path[0], self.mover.NEAR)
        if settle:
            self.mover.settle()

    def put_down(self):
        self.mover.start()
        if not self.is_holding():
            raise Refused(f'Nothing to put down: {self.empty_reason}')
        plan, angle = self.held, self.put_angle.value
        if angle is not None:
            plan = plan_grip(plan.grip, plan.image_pulses, self.config['correction_mm'], plan.highest_z,
                             closing_deg=angle % 180, wrist=self.mover.arm[4])     # not the long way round
            if plan.problem:
                raise Refused(f'Cannot put it down at {angle:.0f}°: '
                              f'{plan.problem.replace(" and take a new image", "")}')
        self.move_above(plan)
        self.hovering = None
        self.go_down(plan)
        self.let_go('the last object was already put down')
        self.mover.move_gripper(geo.GRIPPER_OPEN)
        self.mover.wait(0.3, 'the gripper to open')
        self.go_up(plan)
        self.say(f'Put down at {plan.closing_deg:.0f}°.')

    def nudge(self, direction):
        """Shifts all gripper positions. While the gripper stands above an object, it follows at once."""
        hovering = self.hovering
        correction = [c + d for c, d in zip(self.config['correction_mm'], direction)]
        if max(abs(c) for c in correction) > 40:
            raise Refused('More than 40 mm of correction, something else must be wrong')
        self.config['correction_mm'] = correction
        with open(self.config_file + '.new', 'w') as f:
            json.dump(self.config, f, indent=2)
        os.replace(self.config_file + '.new', self.config_file)
        self.show_correction()

        self.plans = [p if p.problem else self.plan(p.grip) for p in self.plans]
        if hovering is None or self.held is not None:
            return
        plan = next((p for p in self.plans if p.grip is hovering.grip), None)
        if plan is None or plan.problem:
            self.hovering = None
            self.say('This object cannot be reached with the new correction.')
            return
        self.mover.start()
        self.move_above(plan)
        self.say('Corrected.')

    # ---------------------------------------------------------------- picture

    def draw(self):
        """The image the plans were made from, with their numbers. Gray = cannot be reached."""
        if self.rgb is None:
            return
        image = self.rgb.copy()
        for i, plan in enumerate(self.plans):
            grip = plan.grip
            color = (150, 150, 150) if plan.problem else (0, 220, 0) if grip['rating'] == 'good' else (0, 220, 255)
            thick = 3 if i == self.select.value else 1
            center, angle = np.array(grip['center'], float), math.radians(grip['angle'])
            along = np.array([math.cos(angle), math.sin(angle)])
            across = np.array([-along[1], along[0]]) * 8
            half = grip['width'] / 2 * self.fx / grip['depth']

            def pixel(p):
                return tuple(int(round(v)) for v in p)
            cv2.line(image, pixel(center - along * half), pixel(center + along * half), color, thick, cv2.LINE_AA)
            for side in (-1, 1):
                end = center + side * along * half
                cv2.line(image, pixel(end - across), pixel(end + across), color, thick + 1, cv2.LINE_AA)
            position = pixel(center + (12, -12))
            cv2.putText(image, str(i + 1), position, cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 5, cv2.LINE_AA)
            cv2.putText(image, str(i + 1), position, cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2, cv2.LINE_AA)
        ok, jpeg = cv2.imencode('.jpg', image)
        if ok:
            self.picture.object = jpeg.tobytes()
