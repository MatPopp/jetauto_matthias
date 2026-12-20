#!/usr/bin/env python3
# encoding: utf-8
"""Grips objects: one image at the imaging position, then the arm moves blindly by calculation.

The camera does not see the gripper and has no depth readings close to an object. So everything is planned from
one image (grip_plan.py), and while moving only the positions reported by the servos are used: to correct the
sagging of the arm, to notice that it is blocked, and to check if something is between the fingers.
"""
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

import arm_geometry as geo
from grip_plan import plan_grip, safe_way, to_base

CONFIG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'grip_config.json')
ARM = (1, 2, 3, 4, 5)
GRIPPER = 10


class Stopped(Exception):
    pass


class MotionError(Exception):
    pass


class Refused(Exception):
    """Nothing was moved."""


class ArmMover:
    """Moves the servos in short pieces, so that a stop takes effect within a fraction of a second."""
    SPEED = 300.0          # servo steps per second (72 degrees per second)
    SPEED_NEAR = 180.0     # ... down to an object and up again
    SPEED_GRIPPER = 750.0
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

    def read(self, ids=ARM):
        """Real servo positions."""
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

    def wait(self, seconds):
        if self.stop_event.wait(seconds):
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
        n = max(1, math.ceil(distance / speed / self.PIECE))
        for i in range(1, n + 1):
            self.check_stop()
            yield (1 - math.cos(math.pi * i / n)) / 2    # start and end smoothly
            self.wait(self.PIECE)

    def move(self, q, speed=SPEED):
        start, q = self.arm.copy(), np.asarray(q, float)
        for share in self._pieces(np.abs(q - start).max(), speed):
            self._send(start + (q - start) * share, self.PIECE)

    def settle(self):
        """Waits until the arm stands still and corrects what the servos are off by."""
        for attempt in range(4):
            self.wait(0.3)
            off = self.arm - self.read()
            if np.abs(off).max() > self.BLOCKED and attempt > 0:
                raise MotionError(f'Servo {int(np.abs(off).argmax()) + 1} is blocked')
            if np.abs(off).max() <= 1.5:
                return
            if attempt < 3:
                self.sag = np.clip(self.sag + off, -self.MAX_SAG, self.MAX_SAG)
                self._send(self.arm, 0.2)

    def move_gripper(self, pulse, speed=SPEED_GRIPPER):
        start = self.gripper
        for share in self._pieces(abs(pulse - start), speed):
            self.gripper = start + (pulse - start) * share
            self.node.send_servos(self.PIECE, ((GRIPPER, int(round(self.gripper))),))

    def close_gripper(self, closed):
        """Closes until the fingers are stopped, at most to `closed`. Returns (stopped at, command)."""
        while True:
            self.move_gripper(min(closed, self.gripper + 75))
            at = self.read((GRIPPER,))[0]
            if self.gripper >= closed or self.gripper - at > self.STOPPED:
                break
        # Wait until the fingers do not move any more
        for _ in range(15):
            self.wait(0.2)
            before, at = at, self.read((GRIPPER,))[0]
            if abs(at - before) <= 2:
                break
        # Keep squeezing, but not with all the servo has: it gets hot
        self.move_gripper(min(closed, at + self.SQUEEZE))
        self.wait(0.3)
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
            pn.Row(*nudges),
            self.correction_text,
            self.picture)

    def panel(self):
        return self.col

    def say(self, text):
        self.status.object = text
        self.node.get_logger().info(f'Grip: {text}')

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
                try:
                    self.joints.resume(self.mover.commanded())
                finally:
                    self.busy.release()
        threading.Thread(target=work, daemon=True).start()

    # ---------------------------------------------------------------- actions

    def floor_z(self):
        return geo.FLOOR_Z + self.config['correction_mm'][2]

    def travel(self, goal, opening):
        way = safe_way(self.mover.arm, goal, self.config['imaging_pose'], opening, self.floor_z())
        if way is None:
            raise MotionError('No free way from here. Lift the arm with the joysticks first')
        for q in way:
            self.mover.move(q)
        self.mover.settle()

    def go_imaging(self):
        self.hovering = None
        self.say('Moving to the imaging position ...')
        self.mover.start()
        self.travel(self.config['imaging_pose'], geo.pulse_to_opening(self.mover.gripper))
        self.say('At the imaging position.')

    def find_grips(self):
        pose = np.array(self.config['imaging_pose'], float)
        before = self.mover.read()
        if np.abs(before - pose)[:4].max() > 12:
            self.say('The arm is not at the imaging position.')
            return
        self.plans, self.hovering, self.driven = [], None, False
        self.say('Taking an image and looking for grips ...')
        if not self.capture_client.wait_for_service(timeout_sec=3.0):
            raise MotionError('grip_suggestion_node.py is not running')
        done, futures = threading.Event(), []
        self.capture_client.call_async(Trigger.Request()).add_done_callback(
            lambda f: (futures.append(f), done.set()))
        if not done.wait(25.0):
            raise MotionError('No answer from the grip suggestion')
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
        by_object = {}
        for grip in scene['grips']:
            self.mover.check_stop()
            known = by_object.get(grip['object_index'])
            if known is None or known.problem:
                plan = self.plan(grip)
                if known is None or not plan.problem:
                    by_object[grip['object_index']] = plan
        plans = sorted(by_object.values(), key=lambda p: bool(p.problem))   # keeps the ranking
        options = {}
        for i, p in enumerate(plans):
            text = p.problem or f'{p.grip["rating"]}, tilt {p.tilt:.0f}°'
            options[f'{i + 1}: {p.grip["width"]:.0f} mm, {text}'] = i
        self.plans = plans
        self.select.options = options
        if plans:
            self.select.value = 0
        self.draw()
        possible = sum(not p.problem for p in plans)
        self.say(f'{len(plans)} objects, {possible} can be gripped from here.')

    def plan(self, grip):
        return plan_grip(grip, self.image_pulses, self.config['correction_mm'], self.highest_z)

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
        self.travel(plan.path[0], plan.grip['width'])
        if self.held is None:
            self.open_gripper()
        self.hovering = plan

    def open_gripper(self):
        """Completely, so that the fingers pass the object even if the arm is not accurate."""
        self.mover.move_gripper(geo.GRIPPER_OPEN)
        self.mover.wait(0.3)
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
        if not self.is_above(plan):
            self.move_above(plan)
        self.hovering = None
        self.open_gripper()     # may have been changed with the slider since
        self.go_down(plan)

        self.say('Closing ...')
        at, command = self.mover.close_gripper(plan.close_pulse)
        opening, wanted = geo.pulse_to_opening(at), geo.pulse_to_opening(command)
        expected = f'{plan.grip["width"]:.0f} mm'
        if command - at <= self.HELD:
            reason = (f'the fingers closed without resistance to {opening:.0f} mm (servo at {at:.0f}, commanded '
                      f'{command:.0f}), the object should have stopped them at {expected}')
            if plan.grip['width'] < wanted + 2:
                reason += f'. But they only close to {wanted:.0f} mm here, so a thing this thin cannot be noticed'
            self.let_go(reason)
            self.mover.move_gripper(geo.GRIPPER_OPEN)
            self.go_up(plan)
            self.say(f'Nothing between the fingers: {reason}.')
            return
        self.held, self.held_opening, self.mover.hold = plan, opening, command
        self.say(f'Something stops the fingers at {opening:.0f} mm (expected {expected}). Lifting ...')
        self.go_up(plan)
        at = self.mover.read((GRIPPER,))[0]
        after = geo.pulse_to_opening(at)
        if command - at <= self.HELD:
            self.let_go(f'the object slipped out while lifting: the fingers closed from {opening:.0f} mm '
                        f'to {after:.0f} mm, without resistance')
            self.say(f'Nothing in the gripper, {self.empty_reason}.')
        else:
            self.say(f'Holding the object, the fingers are {after:.0f} mm apart (expected {expected}), '
                     f'gripped at {plan.closing_deg:.0f}°.')

    def go_down(self, plan):
        self.say('Going down ...')
        above, grip = plan.path
        sag = self.mover.sag.copy()
        try:
            self.mover.move(grip, speed=self.mover.SPEED_NEAR)
            self.mover.settle()
        except MotionError as e:
            self.mover.sag = sag       # what was learned while blocked is wrong
            self.mover.move(above, speed=self.mover.SPEED_NEAR)
            raise MotionError(f'{e} on the way down, went back up')

    def go_up(self, plan):
        self.mover.move(plan.path[0], speed=self.mover.SPEED_NEAR)
        self.mover.settle()

    def put_down(self):
        self.mover.start()
        if not self.is_holding():
            raise Refused(f'Nothing to put down: {self.empty_reason}')
        plan, angle = self.held, self.put_angle.value
        if angle is not None:
            plan = plan_grip(plan.grip, plan.image_pulses, self.config['correction_mm'], plan.highest_z,
                             closing_deg=angle % 180)
            if plan.problem:
                raise Refused(f'Cannot put it down at {angle:.0f}°: '
                              f'{plan.problem.replace(" and take a new image", "")}')
        self.move_above(plan)
        self.hovering = None
        self.go_down(plan)
        self.let_go('the last object was already put down')
        self.mover.move_gripper(geo.GRIPPER_OPEN)
        self.mover.wait(0.3)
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
