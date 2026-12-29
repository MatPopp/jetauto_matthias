#!/usr/bin/env python3
# encoding: utf-8
"""Grips objects: one image at the imaging position, then the arm moves blindly by calculation.

The camera does not see the gripper and has no depth readings close to an object. So everything is planned from
one image (grip/plan.py), and while moving only the positions reported by the servos are used: to correct the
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

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.mover import GRIPPER, ArmMover, Blocked, MotionError, Refused, Stopped
from jetauto_panel.arm.profile import profile
from jetauto_panel.grip.planner import Planner
from jetauto_panel.grip.plan import WRONG_WAY, fingers_apart, is_flat, is_level, plan_grip, safe_way
from jetauto_panel.paths import GRIP_CONFIG
from jetauto_panel.search.floor import NoFloor, View

CONFIG_FILE = str(GRIP_CONFIG)
HIGHER = 20.0            # mm above its top: what is seen higher hangs in the gripper and does not lie on the floor
OFF_FLOOR = 6.0          # mm: what is so high above the floor is something, as in search/finder.py
BACKGROUND_SHARE = 0.3   # of the image: a larger surface is not an object, as in grip/grip_object.py


def still_there(before, after, index, pixels, mm_per_pixel, near=80.0, least=100.0):
    """After the fingers have closed on object `index`: does it lie there now, or beside it? before, after: (label image: index + 1 per
    pixel, search.floor.View) from the same pose of the arm. pixels: where it was in both. near: mm from its old place, least: mm2 of it
    that are seen."""
    moved = np.float32([[1, 0, pixels[1][0] - pixels[0][0]], [0, 1, pixels[1][1] - pixels[0][1]]])
    grow = np.ones((25, 25), np.uint8)
    (labels, view), size = before, before[0].shape[::-1]
    with np.errstate(invalid='ignore'):
        mine = cv2.dilate((labels == index + 1).astype(np.uint8), grow) > 0
        high = np.nanpercentile(view.height[labels == index + 1], 95) + HIGHER
        others = (_things(labels) & (labels != index + 1)) | (view.valid & (view.height > OFF_FLOOR) & ~mine)     # they lay there before
        others = cv2.dilate(cv2.warpAffine(others.astype(np.uint8), moved, size), grow) > 0
        labels, view = after
        things = (_things(labels) | view.valid & (view.height > OFF_FLOOR)) & view.valid & (view.height < high) & ~others
    things = cv2.morphologyEx(things.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    rows, columns = np.nonzero(things)
    close = np.hypot(columns - pixels[1][0], rows - pixels[1][1]) * mm_per_pixel < near
    return bool(np.count_nonzero(close) * mm_per_pixel ** 2 > least)


def _things(labels):
    large = np.nonzero(np.bincount(labels.ravel()) > BACKGROUND_SHARE * labels.size)[0]
    return (labels > 0) & ~np.isin(labels, large)


class GripWidget:
    TOUCHING = 11.6        # mm: the fingers touch each other (at 10 - 11 mm), if a thing of at least
    NOT_THIN = 10.0        # this width was expected. A thing makes them 5 - 7 mm wider than expected, some 10 mm less
    HELD = 10.0            # servo steps the gripper stays behind its command if something is between the fingers
    NUDGE = 2.0            # mm

    def __init__(self, arm_node, joints_widget, config_file=CONFIG_FILE, state_node=None):
        """state_node: receives the speeds, default: arm_node."""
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
        self.drive_closer = None       # grip/drive_closer.py: what to do if an object is out of reach or badly placed
        self.allowed = lambda plan: True     # which grips find_grips() may take
        self.matters = lambda top: True      # for which objects (top in base_link) find_grips() plans: that takes long
        self.on_closing = lambda: None       # called when the fingers begin to close
        self.planner = Planner()             # the app gives it one with a process of its own
        self.labels = None             # which object a pixel of the image belongs to: index + 1
        self.best_from_here = None     # the plan it came back with: not tried again
        self.on_stop = []              # called by STOP only

        self.capture_client = arm_node.create_client(Trigger, '/grip_suggestion/capture',
                                                     callback_group=arm_node.cb_group)
        (state_node or arm_node).create_subscription(Twist, '/controller/cmd_vel', self.cmd_vel_callback, 1)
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
        self.status = pn.pane.Str('Start with "Imaging position".', sizing_mode='stretch_width')
        self.timing_text = pn.pane.Str('', sizing_mode='stretch_width', styles={'color': '#666', 'font-size': '12px'})
        self.correction_text = pn.widgets.StaticText(name='Correction', value='')
        self.show_correction()
        self.picture = pn.pane.JPG(None, sizing_mode='scale_width')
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
        """STOP: also ends what the hooks of grip actions leave running (self.on_stop)."""
        for hook in self.on_stop:
            hook()
        self.halt()

    def halt(self):
        """Ends the grip action that runs, and everything else that moves the arm (stop_hooks)."""
        self.mover.stop_event.set()
        for hook in self.stop_hooks:
            hook()

    def run(self, name, action):
        """Runs a button's action in a thread of its own. Only one at a time: False if the arm is busy."""
        for hook in self.stop_hooks:
            hook()
        if not self.busy.acquire(blocking=False):
            return False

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
        return True

    def park(self, pose, reason):
        """Moves the arm to the pose and keeps it there: nobody else can move it until the returned function is called.

        Waits until the arm is there. Raises Refused if the arm is busy, MotionError if it does not get there.
        """
        arrived, release, problem = threading.Event(), threading.Event(), []

        def action():
            try:
                self.hovering = None
                self.say(f'{reason}: moving the arm ...')
                self.mover.start()
                self.travel(pose, geo.pulse_to_opening(self.mover.gripper), exact=False)
                self.say(f'{reason}: the arm is kept still.')
            except Stopped:
                problem.append('stopped while the arm was moving')
                raise
            except Exception as e:
                problem.append(str(e))
                raise
            finally:
                arrived.set()
            release.wait()
            self.say(f'{reason}: ended, the arm can be used again.')

        if not self.run(reason, action):
            raise Refused('The arm is busy')
        arrived.wait()
        if problem:
            raise MotionError(problem[0])
        return release.set

    # ---------------------------------------------------------------- actions

    def moved_by_hand(self, gripper):
        """The arm was moved by the keyboard control: what was known about the gripper's place does not hold."""
        self.hovering = None
        if gripper and self.held is not None:
            self.held, self.empty_reason = None, 'the gripper was moved by hand'

    def floor_z(self):
        return geo.FLOOR_Z + self.config['correction_mm'][2]

    def travel(self, goal, opening, exact=True, settle=True):
        """exact: corrects the sagging. settle=False: does not even wait until the arm stands still."""
        way = safe_way(self.mover.arm, goal, self.config['imaging_pose'], opening, self.floor_z())
        if way is None:
            raise MotionError('No free way from here. Lift the arm with the joysticks first')
        self.mover.move_path(way)
        if not settle:
            return
        if exact:
            self.mover.settle()
        else:       # only until it stands still, the exact place does not matter
            self.mover.settle(tolerance=self.LOW_OFF, correct=False, nudge=True)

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
        scene = self.take_image(before)
        self.plan_all(scene)

    def take_image(self, before):
        """The answer of the grip suggestion. before: where the servos 1 - 5 are."""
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
        self.labels = cv2.imread(os.path.join(scene['folder'], 'labels.png'), cv2.IMREAD_UNCHANGED)
        self.image_pulses = (before + after) / 2
        self.highest_z = None
        if scene['nearest_depth']:
            self.highest_z = float(geo.camera_to_base((0, 0, scene['nearest_depth']), self.image_pulses)[2])
        return scene

    def plan_all(self, scene):
        """For every object the best grip that the arm can reach, something flat with level fingers. Otherwise its best one with the reason."""
        planning = time.monotonic()
        by_object = {}
        for grip in scene['grips']:
            self.mover.check_stop()
            known = by_object.get(grip['object_index'])
            if known is None and not self.matters(geo.camera_to_base(grip['point'], self.image_pulses)):
                continue
            if known is None or known.problem or not is_level(known):
                plan = self.plan(grip)
                if not self.allowed(plan):
                    plan.problem = WRONG_WAY
                if known is None or known.problem == WRONG_WAY or not plan.problem and \
                        (known.problem or fingers_apart(plan) < fingers_apart(known)):
                    by_object[grip['object_index']] = plan
        plans = list(by_object.values())
        plans.sort(key=lambda p: bool(p.problem))   # keeps the ranking
        options = {}
        for i, p in enumerate(plans):
            text = 'out of reach, drives closer' if p.problem else f'{p.grip["rating"]}, tilt {p.tilt:.0f}°'
            options[f'{i + 1}: {p.grip["width"]:.0f} mm, {text}'] = i
        self.mover.timing.add('planning', time.monotonic() - planning)
        self.plans = plans
        self.select.options = options
        if plans:
            self.select.value = 0
        self.draw()
        possible = sum(not p.problem for p in plans)
        self.say(f'{len(plans)} objects, {possible} within reach from here.')

    def plan(self, grip):
        return self.planner.call(plan_grip, grip, self.image_pulses, self.config['correction_mm'], self.highest_z)

    def selected(self):
        if not self.plans or self.select.value is None:
            raise Refused('Press "Find grips" first')
        if self.driven:
            raise Refused('The robot has driven since the image. Take a new one')
        plan = self.plans[self.select.value]
        return plan

    def reachable(self, plan):
        """`plan`, or if it is not good from here, the one after driving to a better place (grip/drive_closer.py)."""
        if self.drive_closer is None:
            if plan.problem:
                raise Refused(f'Object {self.select.value + 1}: {plan.problem}')
            return plan
        if plan is self.hovering or plan is self.best_from_here or not self.drive_closer.wanted(plan):
            return plan
        self.best_from_here = self.drive_closer(plan)
        return self.best_from_here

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
        plan = self.reachable(plan)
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

    def release(self, seconds=1.0):
        """Opens the gripper completely. Returns as soon as the fingers are away from the object, not when they are there."""
        free = min(50.0, self.held_opening + 12.0)
        self.let_go('the last object was already put down')
        self.mover.move_gripper(geo.GRIPPER_OPEN)
        end = time.monotonic() + seconds
        while geo.pulse_to_opening(self.mover.read((GRIPPER,))[0]) < free and time.monotonic() < end:
            self.mover.check_stop()

    def is_above(self, plan):
        return self.hovering is plan and np.abs(self.mover.arm - plan.path[0]).max() < 3

    def grip(self):
        plan = self.selected()
        self.mover.start()
        if self.is_holding():
            raise Refused('There is an object in the gripper, put it down first')
        plan = self.reachable(plan)
        self.hovering = None
        self.open_gripper()     # while the arm stands still; may also have been changed with the slider since
        feels, opening = self.can_feel(plan), min(geo.pulse_to_opening(geo.GRIPPER_OPEN), plan.grip['width'] + self.WIDER)
        if feels:               # wide open the fingertips are 2 cm higher than closed: too far to go down
            self.mover.move_gripper(geo.opening_to_pulse(opening))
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
            self.back_up(e, plan)
        if feels:
            self.feel_the_floor(plan, opening)
        self.node.get_logger().info('Grip: servos 1 - 5 before closing: sent ' + ' '.join(f'{v:.0f}' for v in self.mover.arm) + ', read ' +
                                    ' '.join(f'{v:.0f}' for v in self.mover.read()) + f', one finger {fingers_apart(plan):.0f} mm higher')

        self.say('Closing ...')
        self.on_closing()
        at, command = self.mover.close_gripper(plan.close_pulse, geo.opening_to_pulse(plan.grip['width']))
        opening, wanted = geo.pulse_to_opening(at), geo.pulse_to_opening(command)
        expected = f'{plan.grip["width"]:.0f} mm'
        resisted = command - at > self.HELD
        if not resisted:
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
        elif self.touching(after, plan) and self.lies_there(plan):
            self.let_go(f'the fingers closed and touch each other, at {after:.0f} mm, the object should have stopped them at {expected}. '
                        'It still lies there')
            self.mover.move_gripper(geo.GRIPPER_OPEN)
            self.say(f'Nothing between the fingers: {self.empty_reason}.')
        else:
            self.say(f'Holding the object, the fingers are {after:.0f} mm apart (expected {expected}), '
                     f'gripped at {plan.closing_deg:.0f}°.')

    def touching(self, opening, plan):
        """Perhaps only the fingers resist each other (33 of 248 recorded grips), or a soft thing is between them: a plastic bag."""
        return opening <= self.TOUCHING and plan.grip['width'] >= self.NOT_THIN

    def lies_there(self, plan):
        """Looks, with the fingers closed, if the object of the newest image is still on the floor. 2 - 3 s."""
        try:
            before, pulses = (self.labels, self.view()), self.image_pulses
            self.go_imaging()
            self.take_image(self.mover.read())
            self.say('Looking if the object still lies there ...')
            after, K = (self.labels, self.view()), self.K()
        except (MotionError, NoFloor, OSError) as e:           # no image
            self.node.get_logger().info(f'Grip: {e}')
            return True
        pixels = [geo.project(plan.top, at, K) for at in (pulses, self.image_pulses)]
        if before[0] is None or after[0] is None or None in pixels:
            return True
        lies = still_there(before, after, plan.grip['object_index'], pixels, plan.grip['depth'] / self.fx)
        self.node.get_logger().info(f'Grip: the fingers touch each other, the object {"still lies there" if lies else "is gone from the floor: held"}')
        return lies

    def view(self):
        depth = cv2.imread(os.path.join(self.scene['folder'], 'depth.png'), cv2.IMREAD_UNCHANGED)
        return View(depth.astype(float), self.K(), self.image_pulses)

    def K(self):
        with open(os.path.join(self.scene['folder'], 'camera_info.json')) as f:
            return np.array(json.load(f)['k'], float).reshape(3, 3)

    def back_up(self, problem, plan):
        """It did not get down. Raises Blocked if it got up again."""
        self.mover.move(plan.path[0], self.mover.NEAR)
        behind = self.mover.behind(self.UP_AGAIN, 1.0)
        if behind:
            raise MotionError(f'{problem} on the way down, and the arm does not get up again: {behind}')
        raise Blocked(f'{problem} on the way down, went back up', plan.closing_deg)

    UP_AGAIN = 30.0        # servo steps: this near to where it was sent counts as up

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

    # Feeling the floor. 15 touches on 2026-12-29 (tools/floor_test.py): servo 2 stays 3 steps further behind than in free air at
    # 4.8 +- 0.7 mm, never above 6. That is 1 - 2 mm after touching, the arm gives way
    THIN = 6.0             # mm above the floor the fingertips are planned: seen for flat things: 3.7 - 5.5
    WIDER = 16.0           # mm the fingers are open more than the object is wide
    FELT = 3.0             # steps
    DEEPEST = 7.0          # mm further down than the fingertips should touch the floor by calculation: then there is none

    def can_feel(self, plan):
        """Something flat, with the gripper level, beside which the fingers go down to the floor. Always if its height is not known."""
        return is_flat(plan) and is_level(plan) and (plan.target[2] < geo.FLOOR_Z + self.THIN or bool(plan.grip.get('by_color')))

    def feel_the_floor(self, plan, opening):
        """From just above it, 1 mm at a time, until the fingertips press on it a little. Then as high that they touch it when they
        have closed on the object: they get longer meanwhile. Without the floor, or if something is higher: as planned."""
        grip, floor = np.array(plan.path[1], float), self.floor_z()
        tip, closing = geo.tip_position(grip, opening), geo.gripper_pose(grip)[:3, 1]
        level = lambda z, wide: geo.solve((*tip[:2], z), closing, plan.tilt, wide, grip)
        behind, found = [], None
        with self.mover.timing.measure('feeling the floor'):
            for z in np.arange(tip[2], floor - self.DEEPEST, -1.0):
                q = level(z, opening)
                if q is None:
                    break
                self.mover.creep(q)
                behind.append(float((self.mover.arm - self.mover.read())[1]))
                if len(behind) > 4 and np.median(behind[:4]) - behind[-1] >= self.FELT:
                    found = z
                    break
            q = None if found is None or found > floor + 4 else level(found, plan.grip['width'])
            self.mover.move(grip if q is None else q, self.mover.NEAR)
        self.node.get_logger().info('Grip: the floor was not felt' if found is None else f'Grip: the floor was felt {found - floor:+.0f} mm from '
                                    'where it should be' + ', that is something else' * (q is None))

    def go_down(self, plan):
        self.say('Going down ...')
        grip = plan.path[1]
        try:
            self.mover.move(grip, self.mover.NEAR)
            self.mover.settle(tolerance=self.LOW_OFF, correct=False)
        except MotionError as e:
            self.back_up(e, plan)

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
                raise Refused(f'Cannot put it down at {angle:.0f}°: {plan.problem}')
        self.set_down(plan)

    def set_down(self, plan):
        """Puts the held object down as `plan` says (also grip/put_here.py)."""
        self.move_above(plan)
        self.hovering = None
        self.go_down(plan)
        self.release()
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
        """The image the plans were made from, with their numbers. Gray = out of reach from here."""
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
