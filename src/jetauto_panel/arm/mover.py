"""Moves the arm and the gripper: smooth motion, settling, closing on an object, stop at any time. No user interface."""
import contextlib
import math
import threading
import time

import numpy as np

from jetauto_panel.arm.profile import Limits, profile
from jetauto_panel.robot.board_watch import NO_ANSWER

ARM = (1, 2, 3, 4, 5)
GRIPPER = 10


class Stopped(Exception):
    pass


class MotionError(Exception):
    pass


class Blocked(MotionError):
    """On the way down to an object. The arm is up again, something else can be tried. closing_deg: how it was to be gripped."""

    def __init__(self, text, closing_deg):
        super().__init__(text)
        self.closing_deg = closing_deg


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
    SAGS = np.array([0.0, 0.0, 6.0, 0.0, 0.0])      # ... and so much more: servo 3 is 7 - 15 behind when nothing is in its way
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
        silent = list(ids)             # servos without a position, None: no answer at all
        for _ in range(4):
            done, futures = threading.Event(), []
            self.node.query_servo_positions(ids, lambda f: (futures.append(f), done.set()))
            if done.wait(1.0):
                response = futures[0].result()
                if response and response.success and len(response.state) == len(ids) and \
                        all(s.position for s in response.state):
                    return np.array([float(s.position[0]) for s in response.state])
                if response and len(response.state) == len(ids):
                    silent = [i for i, s in zip(ids, response.state) if not s.position]
            else:
                silent = None
            self.check_stop()
            time.sleep(0.1)
        if silent is None:
            raise MotionError(NO_ANSWER)
        raise MotionError(f'No position from servo {", ".join(map(str, silent))}')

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

    def creep(self, q):
        """A tiny step. When it returns, the arm is there."""
        self.check_stop()
        self._send(q, 0.1)
        self.wait(0.2, 'a tiny step')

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

    NUDGE = 30.0           # a servo that is less than this behind may only have stopped a little early

    def settle(self, tolerance=1.5, correct=True, nudge=False):
        """Waits until the arm stands still and corrects what the servos are off by.

        Looks as soon as the last command is over and returns if the arm is within `tolerance` of where it was sent.
        If it is not and two looks in a row show the same, it is not moving any more but sags (or is blocked): with
        `correct` the command is corrected by a soft move, otherwise (or if it stays off) it is blocked.
        nudge: without `correct`, corrects once all the same before a servo that is a little behind counts as blocked.
        Not on the way down to something: that would push on it.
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
                behind = (np.abs(off) - self.SAGS).max()
                again = nudge and corrections == 0 and self.BLOCKED < behind <= self.NUDGE
                if (corrections >= 1 or not correct) and not again and behind > self.BLOCKED:
                    worst = int((np.abs(off) - self.SAGS).argmax())
                    raise MotionError(f'Servo {worst + 1} is blocked: sent {self.arm[worst] + self.sag[worst]:.0f}, '
                                      f'reads {real[worst]:.0f}')
                if corrections >= 3 or not correct and not again:
                    return
                self.sag = np.clip(self.sag + off, -self.MAX_SAG, self.MAX_SAG)
                # to the corrected command, softly
                self._play(profile([self.arm - np.clip(off, -self.MAX_SAG, self.MAX_SAG), self.arm],
                                   Limits(v_max=80.0, a_max=300.0, j_max=2000.0, v_land=40.0, land=10.0), self.PERIOD))
                corrections += 1
                previous = None
                self.wait(0.1, 'the arm to stand still')

    def behind(self, within, seconds):
        """Waits until every servo is as near to its command as this, at most so long. Returns '' or which one is not: a servo
        that is overloaded can ignore its commands without any message."""
        end = time.monotonic() + seconds
        while True:
            real = self.read()
            off = np.abs(self.arm - real)
            if off.max() <= within:
                return ''
            if time.monotonic() > end:
                worst = int(off.argmax())
                return f'servo {worst + 1} was sent to {self.arm[worst]:.0f} but is at {real[worst]:.0f}'
            self.wait(self.SETTLE_POLL)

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
