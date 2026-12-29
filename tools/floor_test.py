#!/usr/bin/env python3
"""How well does the arm feel the floor? It touches the free floor in front of the robot, only the arm moves.

    python tools/floor_test.py look  PICTURE.jpg     imaging position and a picture: is the floor free?
    python tools/floor_test.py press RESULT.json     touches the floor at 5 places, 3 times each
    python tools/floor_test.py press RESULT.json --dry        the same with a simulated arm
    python tools/floor_test.py evaluate RESULT.json  at which height it was felt

The gripper goes down in steps of 1 mm. After each the real positions of the servos are read. It ends when servo 2 or 3 is
`LIMIT` steps further behind its command than in free air, or `DEEPEST` mm below where the floor should be. Ctrl+C: the arm
goes up. How to do all this: tools/ARM_CALIBRATION.md
"""
import json
import os
import signal
import sys

import numpy as np

from arm_tools import Camera, hurry, IMAGING, real_arm
from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.mover import ARM, ArmMover, GRIPPER, Stopped

OPENING = 35.0                       # mm between the fingers
TILT = 0.0
PLACES = {0: 145.0, 8: 149.0, -8: 149.0, 16: 153.0, -16: 153.0}         # degrees seen from the arm: mm from its turning axis
START, DEEPEST, LIMIT, FELT = 16.0, -8.0, 12.0, 3.0         # FELT: servo 2 so many steps further behind means contact


class SimulatedArm:
    """Servos that stay behind like the real ones, and a floor."""
    def __init__(self, floor=1.5):
        self.q, self.gripper, self.floor = IMAGING.copy(), 200.0, floor

    def send_servos(self, duration, positions):
        for i, p in positions:
            if i == GRIPPER:
                self.gripper = p
            else:
                self.q[i - 1] = p

    def query_servo_positions(self, ids, callback):
        q = self.q - [0, -2, 10, 0, 0] + np.random.normal(0, 0.5, 5)
        under = geo.FLOOR_Z + self.floor - geo.tip_position(q, OPENING)[2]
        if under > 0:
            q[1] += 2.6 * under * 0.6
            q[2] -= 2.5 * under * 0.6
        values = {**{i: q[i - 1] for i in ARM}, GRIPPER: self.gripper}

        class Reply:
            success = True
            state = [type('S', (), dict(position=[int(round(values[i]))]))() for i in ids]
        callback(type('F', (), dict(result=lambda self: Reply))())


def pose(degrees, height):
    yaw = np.radians(degrees)
    at = 46.6 + PLACES[degrees] * np.cos(yaw), PLACES[degrees] * np.sin(yaw), geo.FLOOR_Z + height
    q = geo.solve(at, (-np.sin(yaw), np.cos(yaw), 0.0), TILT, OPENING, IMAGING)
    if q is None or geo.collision(q, geo.tip_offset(OPENING)[0], geo.FLOOR_Z - 30, 3.0, 0.0):
        raise SystemExit(f'No free pose at {degrees} deg, {height} mm')
    return q


def heights():
    return np.arange(START, DEEPEST - 0.5, -1.0)


def press(mover, degrees):
    """Goes down until something resists, and up again. Returns one dict for each step."""
    mover.move(pose(degrees, 50.0))
    mover.move(pose(degrees, START), mover.NEAR)
    mover.wait(0.5)
    steps = []
    for height in heights():
        mover._send(pose(degrees, height), 0.12)
        mover.wait(0.25)
        real = mover.read()
        steps.append(dict(height=float(height), sent=mover.arm.tolist(), real=real.tolist(),
                          real_height=float(geo.tip_position(real, OPENING)[2] - geo.FLOOR_Z)))
        behind = np.array([np.array(s['sent']) - s['real'] for s in steps])
        if len(steps) > 4 and np.abs(behind[-1] - np.median(behind[:4], axis=0))[1:3].max() > LIMIT:
            break
    mover.move(pose(degrees, 50.0), mover.NEAR)
    return steps


def show(degrees, steps):
    behind = np.array([np.array(s['sent']) - s['real'] for s in steps])
    extra = behind - np.median(behind[:4], axis=0)
    print(f'{degrees:4d} deg, behind in free air {np.median(behind[:4], axis=0).round(1)}, height sent / real / servo 2, 3 and 4 '
          'further behind:')
    print('   ' + '  '.join(f'{s["height"]:.0f}/{s["real_height"]:.1f}/{e[1]:+.0f},{e[2]:+.0f},{e[3]:+.0f}'
                            for s, e in zip(steps, extra)), flush=True)


def evaluate(results):
    """Prints the height at which the floor was felt, for each touch. Returns them, mm."""
    felt = []
    for r in results:
        behind = np.array([s['sent'][1] - s['real'][1] for s in r['steps']])
        extra = np.abs(behind - np.median(behind[:4]))
        at = next((s['height'] for s, e in zip(r['steps'], extra) if e >= FELT), None)
        print(f'{r["degrees"]:4d} deg, turn {r["turn"] + 1}: ' + ('not felt' if at is None else f'felt at {at:.0f} mm'))
        felt += [] if at is None else [at]
    if felt:
        print(f'{len(felt)} of {len(results)} felt, at {np.mean(felt):.1f} +- {np.std(felt):.1f} mm ({min(felt):.0f} to {max(felt):.0f}). '
              'The third value of correction_mm should be about 1 mm more')
    return felt


def main():
    if len(sys.argv) < 3 or sys.argv[1] not in ('look', 'press', 'evaluate'):
        sys.exit(__doc__)
    what, path, dry = sys.argv[1], sys.argv[2], '--dry' in sys.argv
    if what == 'evaluate':
        evaluate(json.load(open(path)))
        return
    for degrees in PLACES:                       # all of them exist, before anything moves
        for height in (50.0, *heights()):
            pose(degrees, height)
    if dry:
        hurry()
    arm = SimulatedArm() if dry else real_arm()
    mover = ArmMover(arm)
    signal.signal(signal.SIGINT, lambda *_: mover.stop_event.set())
    signal.signal(signal.SIGTERM, lambda *_: mover.stop_event.set())
    mover.start()
    print('servos at the start', mover.arm, 'gripper', mover.gripper, flush=True)
    results = []
    try:
        mover.move(IMAGING)
        mover.wait(0.5)
        print('imaging position, real', mover.read(), flush=True)
        if what == 'look':
            import cv2
            cv2.imwrite(path, Camera(arm).picture())
            print('picture:', path)
            return
        mover.move_gripper(geo.opening_to_pulse(OPENING))
        for turn in range(3):
            for degrees in PLACES:
                steps = press(mover, degrees)
                results.append(dict(degrees=degrees, turn=turn, steps=steps))
                show(degrees, steps)
        mover.move(IMAGING)
    except (Exception, SystemExit, Stopped) as e:
        print(f'{type(e).__name__} {e}: the arm goes up', flush=True)
        mover.stop_event.clear()
        mover.move(IMAGING, mover.NEAR)
    finally:
        if what == 'press':
            with open(path, 'w') as f:
                json.dump(results, f)
            evaluate(results)
        sys.stdout.flush()
        os._exit(0)                             # the threads of ROS do not end by themselves


if __name__ == '__main__':
    main()
