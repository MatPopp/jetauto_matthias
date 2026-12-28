"""Keyboard control (feature_definitions/keyboard_control.md): W A S D drive, the mouse turns the chassis and tilts the
camera (looking down lowers the gripper to the floor, arm/tilt.py), Q / E turn servo 1, Y / C close and open the gripper,
2 looks straight ahead again, Space stops.

The browser reports the held keys and how far the mouse has moved, several times per second (report()). A thread of this
class turns that into smooth speeds. No report, no motion: after SILENCE everything stops.

While active, the joysticks and arm sliders are paused and the arm is reserved (GripWidget.busy). It ends with Esc,
STOP, a grip action, a touched joystick or slider, or when the browser stays silent for GONE.

A choice in the right-click menu hands the robot over to an action (drive/keyboard_actions.py): the loop ends without
ending the browser's capture, and starts again when the action has ended (Handover).
"""
import math
import threading
import traceback
import time

import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm import tilt
from jetauto_panel.arm.mover import ArmMover
from jetauto_panel.drive.approach import Limits
from jetauto_panel.drive.keyboard_motion import DOWN_TIME, Follow, ramp

SPEED = 0.27                 # m/s, two thirds of the joysticks'
BRAKE_TIME = 0.5             # s from full speed to standing
DRIVE_KEYS = ('KeyW', 'KeyA', 'KeyS', 'KeyD')
TURN = 1.0                   # rad/s
TURN_LEAST = Limits.w_min    # rad/s: slower does not turn the robot
PAN = 60.0 / geo.DEG_PER_PULSE      # servo steps per second: 60 degrees per second
TILT = 45.0                  # degrees per second
JOINT = 220.0                # servo steps per second, the most for servos 2 - 4
GRIP = 300.0                 # gripper steps per second, constant (open to closed in 1.5 s)
MOUSE_TURN = math.radians(0.15)     # per pixel
MOUSE_TILT = 0.10            # degrees per pixel
FADE = 45.0                  # degrees of mouse movement until the arm has gone from where it was to its way (arm/tilt.py)
UNLOOK = 60.0                # pixels of vertical mouse movement that end "Look Here"
ABORT_KEYS = ('KeyW', 'KeyA', 'KeyS', 'KeyD', 'KeyQ', 'KeyE', 'Space', 'Click')
ARM_KEYS = ('KeyQ', 'KeyE', 'Digit2', 'Close', 'Open', 'Space')


class Handover:
    """An action from the menu has the robot. Holds what the browser reports meanwhile."""

    def __init__(self, run, name, size, spot, data):
        self.run, self.name, self.size, self.spot = run, name, size, spot
        self.abort = False                  # a drive key or a click: stop the action, then give control back
        self.end_reason = ''                # stop the action and end the keyboard mode
        self.thread = None
        self.update(data)
        self.first_taps = self.taps

    def update(self, data):
        self.keys = set(data.get('keys') or ())
        self.recent = {k for k, v in (data.get('drive') or {}).items() if v > 0}
        self.taps = dict(data.get('taps') or {})
        self.mouse = (float(data.get('x', 0)), float(data.get('y', 0)))
        self.time = time.monotonic()


class KeyboardMode:
    PERIOD = 0.05            # s, 20 cycles per second
    SILENCE = 0.3            # s without a report: stop
    GONE = 2.0               # s without a report: the mode ends
    WATCHDOG = 0.25          # s without a cycle: zero speed. It goes on from there when the loop is back, the mode ends after GONE
    READ = 0.1               # s between two looks at servo 2 and the gripper
    SQUEEZE = 90.0           # gripper: command at most this much further than where the fingers are (they get hot)
    BEHIND = 25.0            # servo 2 this far behind and not moving for STUCK: it cannot go on, no further down
    STUCK = 0.5              # s
    LEAD = 60.0              # servo 2 is never commanded further than this from where it is: no hard pushing
    NOTE = 6.0               # s the result of an action is shown

    def __init__(self, drive_node, drive_widget, arm_node, joints_widget, arm_lock=None,
                 arm_locked_for_driving=lambda: False, busy_driving=lambda: False, before=lambda: None,
                 floor_z=lambda: geo.FLOOR_Z, on_manual=lambda gripper: None, actions=None,
                 looking=lambda: False, stop_looking=lambda: None, holding=lambda: False):
        """arm_lock: GripWidget.busy. arm_locked_for_driving(): the arm is kept still, but driving is fine (3D mapping).
        busy_driving(): the robot drives by itself. before(): ends what else would move the arm ("Look Here").
        floor_z(): height of the floor in the arm's model (mm), with the user's correction.
        on_manual(gripper): afterwards, if the arm was moved; gripper = True if the gripper was, too.
        actions(name, (width, height)): starts a menu action on the picture's centre (drive/keyboard_actions.py).
        looking(): "Look Here" moves the arm. stop_looking(): ends it, without waiting.
        holding(): there is an object in the gripper."""
        self.drive_node, self.drive_widget = drive_node, drive_widget
        self.arm_node, self.joints = arm_node, joints_widget
        self.arm_lock = arm_lock or threading.Lock()
        self.arm_locked_for_driving, self.busy_driving, self.before = arm_locked_for_driving, busy_driving, before
        self.floor_z, self.on_manual = floor_z, on_manual
        self.actions, self.looking, self.stop_looking = actions, looking, stop_looking
        self.holding = holding
        self.handover = None
        self.own_arm = False
        self.ways = {}               # floor height -> tilt.Way
        self.lock = threading.Lock()
        self.listeners = []          # called with (run, active, text[, busy]) on every change
        self.sensitivity = 1.0
        self.run_id = None
        self.ended_runs = set()
        self.thread = None
        self.state = (None, False, '')

    @property
    def active(self):
        return self.handover is not None or self.driving_by_hand

    @property
    def driving_by_hand(self):
        return self.thread is not None and self.thread.is_alive()

    # ------------------------------------------------------------------ from the browser

    def report(self, data):
        """{'run': id of this capture of the mouse, 'keys': [codes held], 'taps': {code: presses since then},
        'drive': {code of W A S D: share of the last 0.5 s it was held}, 'x', 'y': mouse way since then in pixels, 'choice': {'n': counts up, 'action', 'w', 'h': picture size, 'u', 'v': the crosshair, default the middle},
        'end': True when the browser gives up the control}"""
        run = data.get('run')
        if not run:
            return
        with self.lock:
            handover = self.handover
            if handover is not None and run == handover.run:
                self.report_to_action(handover, data)
                return
            if data.get('end'):
                if run == self.run_id and self.active:
                    self.end_reason = self.end_reason or 'ended'
                    self.ending = True
                self.ended_runs.add(run)
                return
            if run in self.ended_runs:
                return
            if run != self.run_id:
                if self.handover is not None or (self.active and not self.ending):
                    self.tell(run, False, 'Another page controls the robot.')
                    return
                try:
                    self.chosen = 0
                    self.start(run)
                except RuntimeError as e:
                    self.ended_runs.add(run)
                    self.tell(run, False, f'Keyboard control not started: {e}')
                    return
            keys = set(data.get('keys') or ())
            x, y = float(data.get('x', 0)), float(data.get('y', 0))
            share = data.get('drive')
            self.share = None if share is None else {k: min(1.0, float(share.get(k, 0))) for k in DRIVE_KEYS}
            recent = {k for k, v in (self.share or {}).items() if v > 0}     # released, but still in the average
            if self.lost:            # keys that were held during the silence count only after a new press
                self.lost, self.blocked, self.mouse = False, keys | recent, (x, y)
                self.taps = dict(data.get('taps') or {})
            self.blocked &= keys | recent
            # a tap can be shorter than a cycle of the loop, or than what the browser sends: it counts, too
            taps = dict(data.get('taps') or {})
            pressed = {k for k, n in taps.items() if n > self.taps.get(k, 0)}
            self.blocked -= pressed
            self.tapped |= pressed | (keys - self.keys)
            self.taps = taps
            self.keys = keys
            self.moved[0] += x - self.mouse[0]
            self.moved[1] += y - self.mouse[1]
            self.mouse = (x, y)
            self.report_time = time.monotonic()
            choice = data.get('choice') or {}
            if choice.get('n', 0) > self.chosen and self.actions is not None and not self.ending:
                self.chosen = choice['n']
                size = (int(choice.get('w') or 640), int(choice.get('h') or 400))
                spot = tuple(min(size[i] - 1, max(0, float(choice.get(k, size[i] / 2)))) for i, k in enumerate('uv'))
                self.handover = Handover(run, str(choice.get('action')), size, spot, data)
                self.handover.thread = threading.Thread(target=self.hand_over, args=(self.handover,), daemon=True)
                self.handover.thread.start()

    def report_to_action(self, handover, data):
        if data.get('end'):
            handover.end_reason = handover.end_reason or 'ended'
            self.ended_runs.add(handover.run)
            return
        handover.update(data)
        if any(handover.taps.get(k, 0) > handover.first_taps.get(k, 0) for k in ABORT_KEYS):
            handover.abort = True

    # ------------------------------------------------------------------ an action has the robot

    def hand_over(self, handover):
        job, result, taken = None, '', False
        try:
            self.hard.set()                          # ends the loop; finish() keeps the run
            self.thread.join(2.0)
            if not handover.abort and not handover.end_reason:
                job = self.actions(handover.name, handover.size, handover.spot)
                while job.running():
                    if time.monotonic() - handover.time > self.GONE:
                        handover.end_reason = handover.end_reason or 'no connection to the browser'
                    if handover.abort or handover.end_reason:
                        job.abort()                  # again every time: it may only just have started something
                    self.tell(handover.run, True, f'{handover.name.upper()}  |  {job.text()}  |  '
                                                  'a drive key or a click stops it', busy=True)
                    time.sleep(0.1)
                result, taken = job.result(), job.taken_over()
            if handover.abort:
                result = f'stopped by you. {result}'
        except Exception as e:
            self.arm_node.get_logger().error(f'Keyboard control, {handover.name}: {traceback.format_exc()}')
            result = str(e)
            if job is not None:
                job.abort()
        self.take_back(handover, result, taken)

    def take_back(self, handover, result, taken):
        with self.lock:
            self.handover = None
            reason = handover.end_reason or ('a joystick was touched' if taken else '')
            if not reason:
                try:
                    self.start(handover.run, resume=handover)
                    self.note, self.note_until = f'{handover.name}: {result}', time.monotonic() + self.NOTE
                    return
                except RuntimeError as e:
                    reason = str(e)
            self.ended_runs.add(handover.run)
        self.tell(handover.run, False, f'Keyboard control ended: {reason}. {handover.name}: {result}')

    # ------------------------------------------------------------------ start / stop

    def start(self, run, resume=None):
        """resume: the Handover after which the same capture of the mouse goes on."""
        if self.thread is not None:
            self.thread.join(1.0)            # the last run is still braking
            if self.thread.is_alive():
                raise RuntimeError('it is still stopping')
        if self.busy_driving():
            raise RuntimeError('the robot drives by itself ("Move Here"), STOP it first')
        # After "Look Here" from the menu the arm goes on looking, and only the chassis is under keyboard control
        self.arm_looks = resume is not None and self.looking()
        self.own_arm = False
        if not self.arm_looks:
            self.before()
            self.own_arm = self.arm_lock.acquire(blocking=False)
            if not self.own_arm and not self.arm_locked_for_driving():
                raise RuntimeError('the arm is busy with a grip action')
        self.run_id = run
        self.keys, self.blocked, self.tapped, self.lost = set(), set(), set(), False
        self.share = None                               # of W A S D, from a browser that averages
        self.taps = {}
        self.moved, self.mouse = [0.0, 0.0], (0.0, 0.0)
        if resume is not None:           # what was pressed and moved meanwhile does not count
            self.blocked, self.keys = resume.keys | resume.recent, set(resume.keys)
            self.taps, self.mouse = dict(resume.taps), resume.mouse
        else:
            self.note, self.note_until = '', 0.0
        self.unlook = 0.0                               # pixels of vertical mouse movement while the arm looks
        self.report_time = self.cycle_time = time.monotonic()
        self.ending, self.end_reason = False, ''
        self.hard = threading.Event()
        self.speed = [0.0, 0.0]                          # vx, vy
        self.stalled = False                             # the watchdog has stopped the chassis
        self.turn = Follow(TURN, math.radians(35), TURN_LEAST)
        self.look = Follow(TILT, 30.0)
        self.pan_speed = 0.0
        self.centering = False
        self.reset_arm()
        self.drive_widget.pause()
        self.drive_widget.interrupt = lambda: self.stop('a joystick was touched', wait=False)
        if self.own_arm:
            self.take_arm()
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()
        threading.Thread(target=self.watchdog, args=(self.thread,), daemon=True).start()

    def reset_arm(self):
        self.q = None
        self.way = None
        self.two = None                                 # measured position of servo 2
        self.gripper = self.gripper_at = None          # command and measured position
        self.angle = 0.0                                # wanted camera tilt
        self.offset = np.zeros(3)                       # servos 2 - 4: where the arm was, beside the way
        self.rest = 1.0                                 # share of the offset that is still there
        self.arm_moved = self.gripper_moved = False
        self.behind_since = None
        self.stuck = False
        self.read_time, self.read_pending = 0.0, False

    def take_arm(self):
        self.joints.pause()
        self.joints.interrupt = lambda: self.stop('the arm was moved by hand', wait=False)
        threading.Thread(target=self.read_arm, daemon=True).start()

    def give_way_to_keys(self, keys, mouse_y):
        """While the arm looks: input for the arm ends that, and the arm comes under keyboard control."""
        self.unlook += mouse_y
        if self.looking():
            if abs(self.unlook) > UNLOOK or any(k in keys for k in ARM_KEYS):
                self.stop_looking()
        elif self.arm_lock.acquire(blocking=False):
            self.arm_looks, self.own_arm = False, True
            self.reset_arm()
            self.take_arm()

    def stop(self, reason='STOP', wait=True):
        """At once, without braking ramp (STOP, joysticks, other actions). Also ends an action from the menu."""
        handover = self.handover
        if handover is not None:
            handover.end_reason = handover.end_reason or reason
            if wait and threading.current_thread() not in (handover.thread, self.thread):
                handover.thread.join(2.0)
        self.end_manual(reason, wait)

    def end_manual(self, reason='another action', wait=True):
        """Ends the control by hand. An action from the menu goes on: it moves the arm and the chassis itself."""
        if not self.driving_by_hand or self.handover is not None:
            return
        self.end_reason = self.end_reason or reason
        self.hard.set()
        if wait and threading.current_thread() is not self.thread:
            self.thread.join(2.0)

    def read_arm(self):
        run = self.run_id
        try:
            mover = ArmMover(self.arm_node)
            q = mover.read()
            gripper = float(mover.read((10,))[0])
            floor = round(float(self.floor_z()), 1)
            if floor not in self.ways:
                self.ways[floor] = tilt.Way(floor)
            way = self.ways[floor]
            if run == self.run_id:
                self.way, self.gripper, self.gripper_at = way, gripper, gripper
                self.angle = min(way.highest, max(way.lowest, tilt.elevation(q)))
                self.opening = geo.pulse_to_opening(gripper)        # at the start
                self.offset = q[1:4] - way.pose(self.angle, self.opening)
                if np.abs(self.offset).max() < 10:                  # the arm is on its way already (e.g. at the floor)
                    self.rest = 0.0
                self.sent = tuple(int(round(v)) for v in q) + (int(round(gripper)),)
                self.two = float(q[1])
                self.q = q.copy()                       # last: the loop starts to move now
        except Exception as e:
            self.arm_node.get_logger().error(f'Keyboard control: no arm, {e}')

    # ------------------------------------------------------------------ the loop

    def run(self):
        last = time.monotonic()
        try:
            while not self.hard.wait(self.PERIOD):
                now = time.monotonic()
                dt, last = min(0.2, now - last), now
                self.cycle_time = now
                if self.stalled:                       # the watchdog has stopped the chassis: speed up again from there
                    self.stalled, self.speed = False, [0.0, 0.0]
                    self.turn.clear()
                    self.turn.speed = 0.0
                with self.lock:
                    silent = now - self.report_time
                    if silent > self.GONE:
                        self.end_reason = self.end_reason or 'no connection to the browser'
                        self.ending = True
                    if silent > self.SILENCE:
                        if not self.lost and not self.ending:
                            self.arm_node.get_logger().info(f'Keyboard control: no report from the browser for {silent:.1f} s')
                        self.lost = True
                    keys = set() if self.lost or self.ending else (self.keys | self.tapped) - self.blocked
                    self.tapped = set()
                    moved, self.moved = self.moved, [0.0, 0.0]
                    asked, mouse_y = set(keys), moved[1]
                    share = None if self.share is None else \
                        {k: v for k, v in self.share.items() if k not in self.blocked}
                    stopping = False
                    if self.lost or self.ending or 'Space' in keys:
                        stopping = 'Space' in keys
                        moved, keys = [0.0, 0.0], set()
                        self.share = None if self.share is None else {}
                        self.turn.clear()
                        self.look.clear()
                        self.centering = False
                    if 'Space' in self.keys or stopping:          # what is held counts again after a new press
                        self.blocked |= (self.keys | {k for k, v in (self.share or {}).items() if v > 0}) - {'Space'}
                if self.hard.is_set():
                    break
                still = self.drive(dt, keys, moved[0], share)
                if self.arm_looks and not self.ending:
                    self.give_way_to_keys(asked, 0.0 if self.lost else mouse_y)
                if self.q is not None:
                    self.watch_servos(now)
                    pulses = self.move_arm(dt, keys, moved[1]) + (self.move_gripper(dt, keys),)
                    changed = tuple((i, p) for i, p, old in zip((1, 2, 3, 4, 5, 10), pulses, self.sent) if p != old)
                    if changed and not self.hard.is_set():
                        self.arm_node.send_servos(0.08, changed)
                        self.sent = pulses
                if self.ending and still:
                    break
                self.tell(self.run_id, not self.ending, self.status(keys))
        except Exception as e:
            self.end_reason = f'error: {e}'
            self.arm_node.get_logger().error(f'Keyboard control failed: {traceback.format_exc()}')
        finally:
            self.finish()

    def drive(self, dt, keys, mouse_x, share=None):
        """Sends the speeds. True if the chassis stands. share: of W A S D, instead of held or not."""
        amount = {k: float(k in keys) if share is None else share.get(k, 0.0) for k in DRIVE_KEYS}
        forward = amount['KeyW'] - amount['KeyS']
        left = amount['KeyA'] - amount['KeyD']
        longer = max(1.0, math.hypot(forward, left))          # not faster at an angle
        target = (forward / longer * SPEED, left / longer * SPEED)
        self.speed = [ramp(v, t, SPEED, dt, BRAKE_TIME) for v, t in zip(self.speed, target)]
        self.turn.add(-mouse_x * MOUSE_TURN * self.sensitivity)
        self.turn.step(dt)
        self.drive_node.publish_velocity(self.speed[0], self.speed[1], self.turn.speed)
        return not any(self.speed) and not self.turn.speed

    def watch_servos(self, now):
        """Asks where servo 2 and the gripper are, without waiting for the answer."""
        if now - self.read_time < (1.0 if self.read_pending else self.READ):
            return
        self.read_time, self.read_pending, run = now, True, self.run_id

        def answer(future):
            self.read_pending = False
            try:
                two, gripper = (float(s.position[0]) for s in future.result().state)
            except Exception:
                return
            if run != self.run_id or self.q is None:
                return
            self.gripper_at, self.two = gripper, two
            now = time.monotonic()
            if abs(two - self.sent[1]) <= self.BEHIND:
                self.behind_since, self.stuck = None, False
            elif self.behind_since is None or abs(two - self.behind_at) > 4:      # behind, but on its way
                self.behind_since, self.behind_at = now, two
            elif now - self.behind_since > self.STUCK:
                self.stuck = True
        self.arm_node.query_servo_positions((2, 10), answer)

    def move_gripper(self, dt, keys):
        """The new gripper command: constant speed while the key is held."""
        direction = ('Close' in keys) - ('Open' in keys)         # more pulses = closed
        if direction > 0:
            limit = min(geo.GRIPPER_CLOSED, self.gripper_at + self.SQUEEZE)
            new = max(self.gripper, min(limit, self.gripper + GRIP * dt))
        elif direction < 0:
            new = min(self.gripper, max(geo.GRIPPER_OPEN, self.gripper - GRIP * dt))
        else:
            new = self.gripper
        if new != self.gripper:
            self.gripper, self.gripper_moved, self.arm_moved = new, True, True
        return int(round(new))

    def move_arm(self, dt, keys, mouse_y):
        """The new servo positions 1 - 5 (integers)."""
        q = self.q.copy()
        opening = geo.pulse_to_opening(self.gripper_at)
        pan = ('KeyQ' in keys) - ('KeyE' in keys)
        if 'Digit2' in keys:
            self.centering = True
        if pan or mouse_y:
            self.centering = False

        # servo 1: more pulses = to the left
        if self.centering:
            room, direction = abs(500 - q[0]), math.copysign(1, 500 - q[0])
        else:
            direction = pan
            room = geo.SERVO_MAX - q[0] if pan > 0 else q[0] - geo.SERVO_MIN
        wanted = direction * min(PAN, math.sqrt(2 * PAN / DOWN_TIME * max(0.0, room)), 10 * max(0.0, room))
        self.pan_speed = ramp(self.pan_speed, wanted, PAN, dt)
        new = q.copy()
        new[0] = min(geo.SERVO_MAX, max(geo.SERVO_MIN, q[0] + self.pan_speed * dt))
        if new[0] != q[0]:
            if tilt.allowed(new, q, opening, self.way.floor_z):
                q = new
            else:
                self.pan_speed = 0.0

        # tilt: mouse up (negative y) = up
        way = self.way
        if self.centering:
            self.look.pending = -self.angle
            q[4] += math.copysign(min(abs(500 - q[4]), PAN * dt), 500 - q[4])
            if abs(q[0] - 500) < 0.5 and abs(q[4] - 500) < 0.5 and abs(self.angle) < 0.3 \
                    and np.abs(self.offset * self.rest).max() < 1:
                self.centering = False
        elif mouse_y:
            self.look.add(-mouse_y * MOUSE_TILT * self.sensitivity)
        self.look.pending = min(way.highest - self.angle, max(way.lowest - self.angle, self.look.pending))
        if self.stuck and self.look.pending < 0:        # servo 2 does not follow: not further down
            self.look.clear()
            self.look.speed = max(0.0, self.look.speed)
        degrees = self.look.step(dt)
        angle = min(way.highest, max(way.lowest, self.angle + degrees))
        # Where the arm was at the start fades out while the mouse moves it, also at the end of the way: from the
        # imaging position the camera looks down already, pushing the mouse down brings the gripper to the floor
        asked = abs(mouse_y) * MOUSE_TILT * self.sensitivity if not self.stuck or mouse_y < 0 else 0.0
        used = max(abs(angle - self.angle), min(asked, TILT * dt)) / FADE
        if self.centering:
            used = max(used, dt)
        rest = max(0.0, self.rest - used)
        offset = self.offset * rest

        # The arm gives way to the closing fingers only as far as it has been brought on its way: with the gripper high
        # up (imaging position), closing it must not move the arm
        at_start = way.pose(angle, self.opening)
        goal = at_start + (1.0 - rest) * (way.pose(angle, opening) - at_start) + offset
        new = q.copy()
        new[1:4] += np.clip(goal - q[1:4], -JOINT * dt, JOINT * dt)
        ahead = abs(new[1] - self.two)
        if ahead > self.LEAD and ahead > abs(q[1] - self.two):      # wait for servo 2
            pass
        elif np.abs(new - q).max() > 1e-6:
            if tilt.allowed(new, q, opening, way.floor_z):
                q, self.angle, self.rest = new, angle, rest
            else:
                self.look.clear()
                self.look.speed = 0.0
        else:
            self.angle, self.rest = angle, rest
        if np.abs(q - self.q).max() > 0.5:
            self.arm_moved = True
        self.q = q
        return tuple(int(round(v)) for v in q)

    def finish(self):
        for _ in range(3):
            try:
                self.drive_node.publish_velocity(0.0, 0.0, 0.0)
            except Exception:
                pass
            time.sleep(0.01)
        self.drive_widget.interrupt = None
        self.drive_widget.resume()
        with self.lock:
            run, self.run_id = self.run_id, None
            handed_over = self.handover is not None and self.handover.run == run
            if not handed_over:
                self.ended_runs.add(run)
        if self.own_arm:
            self.joints.interrupt = None
            try:
                if self.q is not None:
                    self.joints.resume({**{i + 1: round(v) for i, v in enumerate(self.q)}, 10: round(self.gripper)})
                else:
                    self.joints.resume({})
                if self.arm_moved:
                    self.on_manual(self.gripper_moved)
            finally:
                self.arm_lock.release()
                self.own_arm = False
        if not handed_over:
            self.tell(run, False, f'Keyboard control ended: {self.end_reason or "stopped"}.')

    def watchdog(self, thread):
        """The chassis keeps its last speed: zero if the loop hangs."""
        while thread.is_alive():
            late = time.monotonic() - self.cycle_time
            if late > self.WATCHDOG and not self.hard.is_set():
                first, self.stalled = not self.stalled, True
                if late > self.GONE:
                    self.end_reason = self.end_reason or 'the control loop stalled'
                    self.hard.set()
                self.drive_node.publish_velocity(0.0, 0.0, 0.0)          # before anything else
                if first:
                    self.arm_node.get_logger().warn(f'Keyboard control: the loop is late, {late:.2f} s. Chassis stopped')
            time.sleep(0.05)

    # ------------------------------------------------------------------ for the display

    def status(self, keys):
        shown = {'Close': 'Y', 'Open': 'C'}
        names = ' '.join(sorted(shown.get(k, k.replace('Key', '').replace('Digit', '')) for k in keys))
        if self.lost:
            return 'ACTIVE  |  no signal from the browser, stopped'
        if self.arm_looks:
            arm = 'the arm keeps looking at the object (mouse up / down, Q, E, 2, Y, C or Space ends that)'
        elif not self.own_arm:
            arm = 'arm locked (3D mapping): no tilt, no Q / E, no gripper'
        elif self.q is None:
            arm = 'reading the arm ...'
        else:
            arm = f'camera tilt {tilt.elevation(self.q):+.0f}°, gripper {geo.pulse_to_opening(self.gripper_at):.0f} mm open'
            if tilt.elevation(self.q) > 95:
                arm += ' (looks back, upside down)'
            if self.stuck:
                arm += '  |  SERVO 2 DOES NOT FOLLOW: look up'
        note = f'{self.note}  |  ' if time.monotonic() < self.note_until else ''
        return f'ACTIVE  |  {note}{arm}  |  keys: {names or "-"}'

    def tell(self, run, active, text, busy=False):
        """busy: an action from the menu has the robot."""
        if (run, active, text) != self.state:
            self.state = (run, active, text)
            for listener in list(self.listeners):
                try:
                    listener(run, active, text, busy) if busy else listener(run, active, text)
                except Exception as e:
                    # a page that is just closing: a display must never end the control (its page removes it)
                    self.arm_node.get_logger().warn(f'Keyboard control, display: {e}', throttle_duration_sec=5.0)
