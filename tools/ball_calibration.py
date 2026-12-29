#!/usr/bin/env python3
"""How far beside where it is sent does the gripper close? Measured with the orange ball, only the arm moves.

    python tools/ball_calibration.py measure RESULT.json [--dry] [--wrists 495,120,870] [--shifts 0,4,-4] [--correction 14,6,6] [--side 1.5]
    python tools/ball_calibration.py evaluate RESULT.json [MORE.json]

measure: grips more and more beside the ball, at right angles to the closing direction, until it rolls away. The middle between
the two edges is where the gripper should have been sent. If the ball has rolled out of reach, the program waits until it is
put back. Ctrl+C: the arm goes up. evaluate: what to enter as correction. How to do all this: tools/ARM_CALIBRATION.md
"""
import json
import math
import os
import signal
import sys
import time
from dataclasses import replace

import numpy as np

from arm_tools import Camera, hurry, IMAGING, real_arm
from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.mover import ArmMover, GRIPPER, Stopped
from jetauto_panel.grip.plan import PlanConfig, _find_path, safe_way
from jetauto_panel.paths import GRIP_CONFIG

CFG = replace(PlanConfig(), tilts=(0, 2, -2, 3, -3, 5, -5, 10, -10, 15, 20, 25, 30))
PLACE = 187.0, 11.0          # mm, base_link: the ball is put back here, the gripper can stand upright there at any angle
HOVER, WIDTH = 50.0, 36.0
HEIGHT = 9.0                 # mm of the fingertips above the floor: they get 6 mm longer until they touch each other
HELD, WELL = 20.0, 30.0      # mm between the fingers: empty they close to 12, a ball that is only pinched at its edge leaves 23


class BallCamera(Camera):
    def ball(self, pulses):
        """(x, y, radius) of the ball in base_link, mm, by its colour, or None."""
        import cv2
        im = self.picture()
        tone = cv2.cvtColor(im, cv2.COLOR_BGR2LAB)[..., 1].astype(np.float32)
        red = cv2.GaussianBlur(tone, (5, 5), 0) - np.median(tone)               # redder than the floor in this light
        red = (red > max(6.0, np.percentile(red, 99.0) / 2)).astype(np.uint8)
        n, _, stats, centres = cv2.connectedComponentsWithStats(cv2.morphologyEx(red, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8)))
        found = [i for i in range(1, n) if stats[i][4] > 800 and 0.75 < stats[i][2] / stats[i][3] < 1.33]
        if not found:
            return None
        i = max(found, key=lambda i: stats[i][4])
        x, y, w, h = stats[i][:4]
        if x < 3 or y < 3 or x + w > im.shape[1] - 3 or y + h > im.shape[0] - 3:
            return None
        return place(centres[i], (w + h) / 4.0, self.K, pulses)


def place(pixel, radius, K, pulses):
    eye = geo.camera_to_base((0.0, 0.0, 0.0), pulses)
    ray = geo.camera_to_base(geo.unproject(*pixel, 100.0, K), pulses) - eye
    r = 18.0
    for _ in range(5):
        at = eye + ray * ((geo.FLOOR_Z + r - eye[2]) / ray[2])
        r = radius / K[0, 0] * math.dist(eye, at)
    return float(at[0]), float(at[1]), float(r)


class Simulated:
    """A ball, an arm that goes a bit beside where it is sent, and a camera."""
    ERROR, SIDE, REACH = np.array([-17.0, -11.0]), -4.0, 7.0      # mm: base_link, along the z axis of the gripper, ball is held

    def __init__(self):
        self.pos = {**dict(zip(range(1, 6), IMAGING)), GRIPPER: 300.0}
        self.at, self.held, self.rng = np.array([205.0, 20.0]), None, np.random.default_rng(1)

    def really(self):
        q = [self.pos[i] for i in range(1, 6)]
        pose = geo.gripper_pose(q)
        return geo.tip_position(q, WIDTH)[:2] + self.ERROR + self.SIDE * pose[:2, 2], pose[:2, 1]

    def send_servos(self, duration, targets):
        targets = dict(targets)
        if GRIPPER in targets:
            wide = 2 * math.sqrt(18.0 ** 2 - (self.held or 0.0) ** 2)
            pulse, stop = targets[GRIPPER], geo.opening_to_pulse(wide)
            low = geo.tip_position([self.pos[i] for i in range(1, 6)], WIDTH)[2] < geo.FLOOR_Z + 25
            if self.held is None and low and pulse > stop:
                at, close = self.really()
                off = self.at - at
                across = off - close * (off @ close)
                if np.hypot(*off) < 26:
                    if np.hypot(*across) < self.REACH:
                        self.held = float(across @ (-close[1], close[0]))          # it turns with the gripper
                    else:
                        self.at = self.at + across / np.hypot(*across) * 30
            elif self.held is not None and pulse < stop - 20:
                at, close = self.really()
                self.at, self.held = at + self.held * np.array([-close[1], close[0]]) + self.rng.normal(0, 0.7, 2), None
            if self.held is None:
                self.pos.update(targets)
                return
            stop = geo.opening_to_pulse(2 * math.sqrt(18.0 ** 2 - self.held ** 2))
            targets[GRIPPER] = min(pulse, stop) if self.held is not None else pulse
        self.pos.update(targets)

    def query_servo_positions(self, ids, callback):
        class Reply:
            success, state = True, [type('S', (), dict(position=[int(round(self.pos[i]))]))() for i in ids]
        callback(type('F', (), dict(result=lambda self: Reply))())

    def ball(self, pulses):
        if self.held is not None:
            return None
        if not (160 < self.at[0] < 270 and abs(self.at[1]) < 70):
            self.at = np.array([205.0, 20.0])                     # somebody puts it back
        return (*(self.at + self.rng.normal(0, 0.4, 2)), 16.0)


class Calibration:
    def __init__(self, arm, camera, correction):
        self.mover, self.camera, self.log, self.correction = ArmMover(arm), camera, [], np.array(correction, float)

    def travel(self, goal, opening, limits=None):
        way = safe_way(self.mover.arm, goal, IMAGING, opening, geo.FLOOR_Z + self.correction[2])
        if way is None:
            raise RuntimeError('no free way for the arm')
        self.mover.move_path(way, limits)

    def look(self, wait=90.0):
        """(x, y, r) of the ball lying still, from the imaging position. Waits until it is put back."""
        self.travel(IMAGING, WIDTH)
        self.mover.settle(tolerance=8.0, correct=False, nudge=True)
        end, before, told = time.monotonic() + wait, None, False
        while time.monotonic() < end:
            self.mover.check_stop()
            seen = self.camera.ball(self.mover.read())
            if seen and before and math.dist(seen[:2], before[:2]) < 1.0:
                return tuple((np.array(seen) + before) / 2)
            if seen is None and not told:
                told = True
                print('  the ball is not in the picture: please put it before the robot', flush=True)
            before = seen
            self.mover.wait(0.1)
        raise RuntimeError('no ball')

    def plan(self, xy, wrist):
        """[above, down] for the fingertips at xy (what is meant, without the correction), and the tilt. None: out of reach."""
        yaw = math.atan2(xy[1], xy[0] - 46.6)
        start = IMAGING.copy()
        start[4] = wrist
        angle = math.radians((495 - wrist) * geo.DEG_PER_PULSE) + math.pi / 2 + yaw
        closing = np.array([math.cos(angle), math.sin(angle), 0.0])
        target = np.array([*xy, geo.FLOOR_Z + HEIGHT])
        return _find_path(target, closing, WIDTH, geo.FLOOR_Z + HOVER, start, self.correction, CFG)[0]

    def grip(self, xy, wrist):
        """Closes at xy. Returns True if the ball is held. The arm is up then."""
        plan = self.plan(xy, wrist)
        if plan is None:
            return None
        (above, down), tilt = plan
        self.mover.move_gripper(geo.GRIPPER_OPEN)
        self.mover.gripper_arrives()
        self.travel(above, WIDTH)
        self.mover.move(down, self.mover.NEAR)
        self.mover.settle(tolerance=8.0, correct=False)
        read = self.mover.read()
        closed = geo.opening_to_pulse(geo.opening_for_reach(geo.tip_offset(WIDTH)[0] + HEIGHT - 2.0))
        self.mover.close_gripper(min(geo.GRIPPER_CLOSED, closed), geo.opening_to_pulse(WIDTH))
        self.mover.move(above, self.mover.NEAR)
        opening = geo.pulse_to_opening(self.mover.read((GRIPPER,))[0])
        self.last = dict(sent=[float(v) for v in down], read=read.tolist(), tilt=tilt, opening=float(opening))
        return opening > HELD

    def release(self, xy, wrist):
        above, down = self.plan(xy, wrist)[0]
        self.travel(above, WIDTH)
        self.mover.move(down, self.mover.NEAR)
        self.mover.settle(tolerance=8.0, correct=False)
        self.mover.move_gripper(geo.opening_to_pulse(WIDTH + 4.0), speed=80.0)          # until it is just free: it must not roll
        self.mover.wait(1.0)
        self.mover.move_gripper(geo.GRIPPER_OPEN, speed=150.0)
        self.mover.wait(0.5)
        self.mover.move(above, self.mover.NEAR)

    SHIFTS = 0.0, 4.0, -4.0, 7.0, -7.0, 10.0, -10.0, 14.0, -14.0, 18.0, -18.0
    UPRIGHT = 10                  # deg of tilt at most for a measurement

    def fetch(self, wrist, shift):
        """The ball where the gripper can stand nearly straight above it. (ball, where to grip). Brings it there or waits for it."""
        for _ in range(6):
            ball = self.look()
            plan = self.plan(ball[:2], wrist)
            if plan is not None:
                aim = np.array(ball[:2]) + shift * beside(closing(plan[0][1]))
                plan = self.plan(aim, wrist)
                if plan is not None and abs(plan[1]) <= self.UPRIGHT:
                    return ball, aim
            across = np.array(ball[:2]) + (self.best, 0.0)
            if self.plan(across, 495) is not None and self.grip(across, 495):
                self.release(PLACE, 120)
                print(f'  ball at {np.round(ball[:2])}: brought back to the middle', flush=True)
            else:
                print(f'  ball at {np.round(ball[:2])}: please put it 5 cm before the robot, in the middle', flush=True)
                self.mover.wait(5.0)
        raise RuntimeError('the ball does not stay where it can be gripped')

    def edges(self, wrists):
        self.best = 0.0                                              # mm forward that is known to be better already
        for wrist in wrists:
            held, missed = [], []
            for shift in self.SHIFTS:
                if any(min(h, shift) < m < max(h, shift) for h in held for m in missed):
                    continue                                         # beyond an edge
                ball, aim = self.fetch(wrist, shift)
                got = self.grip(aim, wrist)
                entry = dict(wrist=wrist, shift=shift, ball=ball, held=bool(got), correction=self.correction.tolist(),
                             side=geo._TIP_SIDE, **self.last)
                if got:
                    self.release(PLACE, 120)
                else:
                    entry['after'] = self.look()
                (held if got else missed).append(shift)
                self.log.append(entry)
                print(f'servo 5 at {wrist}, {shift:+.0f} mm: ' + (f'held, fingers {self.last["opening"]:.1f} mm apart' if got else
                      f'missed, rolled by {np.round(np.subtract(entry["after"], ball)[:2])}') + f', tilt {self.last["tilt"]}, ball at '
                      f'{np.round(ball[:2])}', flush=True)
            if wrist == 495 and held:
                self.best = (min(held) + max(held)) / 2


def closing(q):
    """Unit vector, seen from above: where the gripper's own y axis points to."""
    c = geo.gripper_pose(q)[:2, 1]
    return c / np.hypot(*c)


def beside(c):
    """At right angles to the closing direction c: forward, or left if the gripper closes forward / back."""
    b = np.array([-c[1], c[0]])
    return b if b @ ((1.0, 0.0) if abs(b[0]) > abs(b[1]) else (0.0, 1.0)) > 0 else -b


def evaluate(log):
    """Prints and returns the better (correction, side), or None if edges are missing.

    The middle between the edges is a sum of three things: too far back, too far right (both fixed to the robot), and beside the
    middle of the gripper, along its z axis, which turns with the wrist. Three angles of the wrist tell them apart.
    """
    if len({(*e['correction'], e['side']) for e in log}) > 1:
        sys.exit('These files were measured with different corrections')
    rows, middles, complete = [], [], True
    for wrist in dict.fromkeys(e['wrist'] for e in log):
        grips = [e for e in log if e['wrist'] == wrist]
        held = sorted(e['shift'] for e in grips if e['held'] and e['opening'] > WELL)
        missed = sorted(e['shift'] for e in grips if not (e['held'] and e['opening'] > WELL))
        print(f'servo 5 at {wrist}: held at {held}, missed at {missed}', end='')
        below, above = [m for m in missed if held and m < held[0]], [m for m in missed if held and m > held[-1]]
        if not below or not above:
            print(': no edge on ' + ('one side' if below or above else 'both sides'))
            complete = False
            continue
        q = np.array(min(grips, key=lambda e: abs(e['tilt']))['sent'])
        d = beside(closing(q))
        rows.append([*d, geo.gripper_pose(q)[:2, 2] @ d])
        middles.append((below[-1] + held[0] + held[-1] + above[0]) / 4)
        print(f': best {middles[-1]:+.1f} mm {"forward" if d[0] > 0.7 else "left"}')
    if not complete or np.linalg.matrix_rank(rows, tol=0.3) < 3:
        print('Not enough for a correction: both edges are needed with servo 5 at 495, 120 and 870')
        return None
    forward, left, along = np.linalg.lstsq(np.array(rows), np.array(middles), rcond=None)[0]
    x, y, z = log[0]['correction']
    correction, side = [round(float(x + forward), 1), round(float(y + left), 1), z], round(float(log[0]['side'] - along), 1)
    print(f'To be added: {forward:+.1f} mm forward, {left:+.1f} mm left, {along:+.1f} mm along the z axis of the gripper')
    print(f'config/grip_config.json: "correction_mm": {correction} (measured with {log[0]["correction"]})')
    print(f'src/jetauto_panel/arm/geometry.py: _TIP_SIDE = {side} (measured with {log[0]["side"]})')
    return correction, side


def option(name, default):
    return [float(v) for v in sys.argv[sys.argv.index(name) + 1].split(',')] if name in sys.argv else default


def measure(path):
    dry = '--dry' in sys.argv
    correction = option('--correction', json.loads(GRIP_CONFIG.read_text())['correction_mm'])
    geo._TIP_SIDE = option('--side', [geo._TIP_SIDE])[0]
    if dry:
        hurry()
        arm = camera = Simulated()
    else:
        arm = real_arm()
        camera = BallCamera(arm)
    run = Calibration(arm, camera, correction)
    run.SHIFTS = option('--shifts', run.SHIFTS)
    camera.check_stop = run.mover.check_stop
    for s in (signal.SIGINT, signal.SIGTERM):
        signal.signal(s, lambda *_: run.mover.stop_event.set())
    run.mover.start()
    try:
        run.edges([int(w) for w in option('--wrists', (495, 120, 870))])
        run.travel(IMAGING, WIDTH)
    except (Exception, Stopped) as e:
        print(f'{type(e).__name__} {e}: the arm goes up', flush=True)
        run.mover.stop_event.clear()
        run.mover.move(IMAGING, run.mover.NEAR)
    finally:
        with open(path, 'w') as f:
            json.dump(run.log, f)
    evaluate(run.log)
    sys.stdout.flush()
    os._exit(0)                                 # the threads of ROS do not end by themselves


if __name__ == '__main__':
    if len(sys.argv) < 3 or sys.argv[1] not in ('measure', 'evaluate'):
        sys.exit(__doc__)
    if sys.argv[1] == 'measure':
        measure(sys.argv[2])
    else:
        evaluate([e for path in sys.argv[2:] for e in json.load(open(path))])
