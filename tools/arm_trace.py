#!/usr/bin/env python3
# encoding: utf-8
"""Measures how the real arm follows a move: commanded vs. real position of the servos, lag and error at the stop.

**This moves the arm** (not the wheels): between the imaging pose and the "above" pose of a virtual object 19 cm in
front of the robot. Keep the area in front of the arm free, the gripper stays as it is. Do not run it together with
the panel server's grip buttons or the joystick of the arm.

    python tools/arm_trace.py current 250            # the move of ArmMover.move, 250 steps/s (what "Grip" did)
    python tools/arm_trace.py current 170 2          # ... twice
    python tools/arm_trace.py profile 0.05 0.1 [V A J]  # arm/profile.py, commands every 0.05 s lasting 0.1 s

Prints, for servos 2 and 3 (the ones that carry the arm): the largest lag behind the command, the lag and error
after the move, the time until it is within 2 steps, and the overshoot. The raw trace is written to a csv file.
"""
import csv
import os
import sys
import threading
import time

import numpy as np
import rclpy

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'tests'))
from jetauto_panel.arm import geometry as geo
from jetauto_panel.grip.plan import plan_grip, safe_way
from jetauto_panel.arm.profile import Limits, profile
from jetauto_panel.grip.grip_widget import ARM, ArmMover
from jetauto_panel.arm.joints_widget import HiwonderArmNode
from test_grip_execution import IMAGING, grip_at

SERVOS = (2, 3)


class Recorder:
    """Reads the positions of the arm servos as fast as the driver answers and notes every command."""

    def __init__(self, node):
        self.node = node
        self.reads, self.commands = [], []         # (time, positions of servos 1 - 5), (time, {servo: pulse})
        self.running = False
        send = node.send_servos

        def noting(duration, targets):
            self.commands.append((time.monotonic(), dict(targets)))
            send(duration, targets)
        node.send_servos = noting

    def start(self):
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False
        self.thread.join(2.0)

    def _loop(self):
        while self.running:
            done, got = threading.Event(), []
            self.node.query_servo_positions(list(ARM), lambda f: (got.append(f.result()), done.set()))
            if done.wait(1.0) and got[0] and got[0].success and all(s.position for s in got[0].state):
                self.reads.append((time.monotonic(), np.array([s.position[0] for s in got[0].state], float)))


def analyse(recorder, since, target, label):
    """Numbers for the servos 2 and 3 of one move that ended at the pose `target`."""
    reads = [(t, p) for t, p in recorder.reads if t >= since]
    commands = [(t, c) for t, c in recorder.commands if t >= since]
    if not reads or not commands:
        print(f'{label}: nothing recorded')
        return None
    end = commands[-1][0]                      # the last command was sent here
    result = {}
    for servo in SERVOS:
        i = servo - 1
        times = np.array([t for t, _ in reads])
        real = np.array([p[i] for _, p in reads])
        command_times = np.array([t for t, c in commands if servo in c])
        command_values = np.array([c[servo] for t, c in commands if servo in c])
        commanded = command_values[np.clip(np.searchsorted(command_times, times, side='right') - 1, 0, None)]
        lag = commanded - real
        moving = times <= end
        after = times > end
        goal = target[i]
        within = np.flatnonzero(after & (np.abs(real - goal) <= 2))
        direction = np.sign(goal - real[0]) or 1.0
        result[servo] = dict(
            max_lag=float(np.abs(lag[moving]).max()) if moving.any() else float('nan'),
            speed=float(np.abs(np.diff(real) / np.diff(times)).max()) if len(real) > 1 else float('nan'),
            lag_at_end=float(abs(goal - real[moving][-1])) if moving.any() else float('nan'),
            settled=float(times[within[0]] - end) if within.size else float('inf'),
            final_error=float(real[after][-1] - goal) if after.any() else float('nan'),
            overshoot=float(max(0.0, direction * (real[after] - goal).max())) if after.any() else float('nan'))
        print(f'{label} servo {servo}: max lag {result[servo]["max_lag"]:5.1f}  peak speed {result[servo]["speed"]:5.0f}/s  '
              f'error at the end of the command {result[servo]["lag_at_end"]:5.1f}  within 2 steps after '
              f'{result[servo]["settled"]:.2f} s  error after 1.5 s {result[servo]["final_error"]:+5.1f}  '
              f'overshoot {result[servo]["overshoot"]:4.1f}')
    return result


def save(recorder, path):
    with open(path, 'w', newline='') as f:
        out = csv.writer(f)
        out.writerow(['t', 'kind'] + [f'servo{i}' for i in ARM])
        for t, p in recorder.reads:
            out.writerow([f'{t:.4f}', 'read'] + [f'{v:.0f}' for v in p])
        for t, c in recorder.commands:
            out.writerow([f'{t:.4f}', 'command'] + [c.get(i, '') for i in ARM])


def poses():
    """The imaging pose and the pose above a virtual object 29 mm high, 190 mm in front of the robot."""
    plan = plan_grip(grip_at(190, 10, 29, 29), IMAGING, (14.0, 6.0, 4.0))
    assert not plan.problem, plan.problem
    return np.array(IMAGING, float), np.array(plan.path[0], float)


def play(mover, waypoints, limits, period, length):
    """Sends the points of the profile every `period` s, each command lasting `length` s."""
    points = profile(waypoints, limits, period)
    begin = time.monotonic()
    for p in points[1:]:
        while time.monotonic() < begin + p.t - period:
            time.sleep(0.002)
        mover._send(p.q, length)


def main(argv):
    mode = argv[1] if len(argv) > 1 else 'current'
    rclpy.init()
    node = HiwonderArmNode()
    spin = threading.Thread(target=lambda: rclpy.spin(node), daemon=True)
    spin.start()
    while not node.get_servo_client.wait_for_service(timeout_sec=1.0):
        print('waiting for the servo service ...')
    recorder = Recorder(node)
    mover = ArmMover(node)
    imaging, above = poses()
    mover.start()
    print('arm now at', mover.arm.round().tolist(), ' imaging', imaging.tolist(), ' above', above.round().tolist())

    # Gently to the imaging pose first, by the way that the grip uses, never through the floor
    opening = geo.pulse_to_opening(mover.gripper)
    way = safe_way(mover.arm, imaging, imaging, opening)
    if way is None:
        sys.exit('No free way to the imaging pose from here, lift the arm by hand with the joysticks first')
    for q in way:
        mover.move(q, Limits(v_max=100.0, a_max=300.0, j_max=2000.0))
    mover.settle()

    if mode == 'current':
        speed = float(argv[2]) if len(argv) > 2 else 250.0
        repeats = int(argv[3]) if len(argv) > 3 else 1
        period = length = accel = jerk = 0
    else:       # profile PERIOD DURATION [V_MAX [A_MAX [J_MAX]]]
        period, length = float(argv[2]), float(argv[3])
        speed = float(argv[4]) if len(argv) > 4 else 300.0
        accel = float(argv[5]) if len(argv) > 5 else 900.0
        jerk = float(argv[6]) if len(argv) > 6 else 6000.0
        repeats = 1
    recorder.start()
    time.sleep(0.3)
    results = []
    for n in range(repeats):
        started = time.monotonic()
        if mode == 'current':
            mover.move(above, Limits(v_max=speed, a_max=900.0, j_max=6000.0))
        else:
            play(mover, [imaging, above], Limits(v_max=speed, a_max=accel, j_max=jerk), period, length)
        time.sleep(1.5)
        results.append(analyse(recorder, started, above, f'down {n + 1} ({mode} {speed:.0f} {period} {length})'))
        for q in (imaging,):                      # back, slowly
            mover.move(q, Limits(v_max=120.0, a_max=400.0, j_max=3000.0))
        time.sleep(1.0)
    recorder.stop()
    path = os.path.join(os.environ.get('ARM_TRACE_DIR', '/tmp'), f'arm_trace_{mode}_{int(time.time())}.csv')
    save(recorder, path)
    print('trace written to', path)
    sys.stdout.flush()
    os._exit(0)          # the spinning thread would complain at a normal exit


if __name__ == '__main__':
    main(sys.argv)
