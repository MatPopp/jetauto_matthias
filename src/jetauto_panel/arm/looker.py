#!/usr/bin/env python3
# encoding: utf-8
"""Keeps the camera looking at the followed object ("Look Here"). Only the arm (servos 1 - 4) moves.

While it runs, the sliders and joysticks of the arm are paused. It ends with STOP, with any arm input of the user,
or `stop()`. The robot is not driven by this; the user drives, or later "Move Here" does.

Every cycle: the object's place (object_follower.ObjectFollower.target, in the odom frame) is turned into base_link
with the current odometry, arm_geometry.look_at() gives the servo positions that centre it, and the servos follow
that followed like a critically damped spring, with the speed of the aim from odometry added (feedforward: while the robot turns
and drives, the camera stays on the object without lag); no overshoot even if the target jumps.
"""
import math
import threading
import time

import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.mover import ArmMover, MotionError


class Tracking:
    """Moves servo positions c towards a goal that may move. The goal's velocity (feedforward) is known, so a moving goal
    is followed without lag; a jump of the goal is followed without overshoot (critically damped, braking curve)."""

    def __init__(self, start, speed, omega, accel, jerk, brake):
        self.c = np.array(start, float)
        self.v = np.zeros_like(self.c)
        self.a = np.zeros_like(self.c)
        self.speed, self.omega, self.accel, self.jerk, self.brake = speed, omega, accel, jerk, brake

    def step(self, goal, goal_velocity, dt, substep=0.02):
        n = max(1, int(round(dt / substep)))
        h = dt / n
        for _ in range(n):
            error = goal - self.c
            wanted = self.omega ** 2 * error - 2 * self.omega * (self.v - goal_velocity)
            wanted = np.clip(wanted, -self.accel, self.accel)
            self.a += np.clip(wanted - self.a, -self.jerk * h, self.jerk * h)
            v = self.v + self.a * h
            # braking curve: relative to the goal, the speed must allow stopping at it
            allowed = np.sqrt(2 * self.brake * self.accel * np.abs(error))
            v = goal_velocity + np.clip(v - goal_velocity, -allowed, allowed)
            self.v = np.clip(v, -self.speed, self.speed)
            self.c = self.c + self.v * h
        return self.c


class ArmLooker:
    PERIOD = 0.1            # s
    SPEED = 260.0           # servo steps per second: the pan has to keep up with a turning chassis (0.6 rad/s = 143)
    OMEGA = 7.0             # rad/s: the servos follow the aim like a critically damped spring (no overshoot)
    ACCEL = 1200.0          # steps per second per second
    JERK = 12000.0          # steps per second per second per second: starts softly
    BRAKE = 0.5             # share of ACCEL the braking curve counts on
    LEAD = 0.1              # s: the aim is also calculated for this moment ahead, to know how fast it changes
    SERVO_LAG = 0.12        # s: the servos arrive this much later than commanded, the commands are sent ahead of it
    SETTLED = 4.0           # servo steps from the aim that count as "looks at it"
    MAX_ERROR = 40.0        # pixels: more is "cannot get it to the image centre"

    def __init__(self, arm_node, joints_widget, follower, reference, grip_widget=None):
        self.node = arm_node
        self.joints = joints_widget
        self.follower = follower
        self.reference = np.asarray(reference, float)[:4]      # imaging position, servos 1 - 4
        self.grip = grip_widget
        self.text = ''                                          # what it does, for the status line
        self.on_end = lambda reason: None
        self.on_text = lambda text: None
        self.stop_event = threading.Event()
        self.thread = None
        self.end_reason = ''
        self.q5 = 500.0
        self.goal_velocity = np.zeros(4)                        # steps per second, how fast the aim changes now
        self.settled = False                                    # the commands have reached the aim and do not change any more
        self.widest = None                                      # rad: farther aside it does not turn, it waits there for the object
        self.side = 0.0                                         # on which side: 1 left, -1 right
        self.beyond = 0.0                                       # mm: aim this far behind the object (seen from the robot)

    @property
    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self, inside_grip=False):
        """inside_grip: called by the grip action that has the arm (grip/put_here.py)."""
        if self.running:
            return
        if not inside_grip and self.grip is not None and self.grip.busy.locked():
            raise RuntimeError('the arm is busy with a grip action')
        if self.follower.target is None:
            raise RuntimeError('the position of the object is not known')
        self.stop_event.clear()
        self.settled, self.side = False, 0.0
        self.end_reason = ''
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def stop(self, reason='stopped', wait=True):
        if not self.running:
            return
        self.end_reason = self.end_reason or reason
        self.stop_event.set()
        if wait and threading.current_thread() is not self.thread:
            self.thread.join(2.0)

    def user_input(self):
        """Called by the arm widgets when the user touches them while this runs."""
        self.stop('the arm was moved by hand', wait=False)

    # ------------------------------------------------------------------ the loop

    def run(self):
        sent = None
        c = None
        self.joints.pause()
        self.joints.interrupt = self.user_input
        try:
            mover = ArmMover(self.node)
            real = mover.read()
            c, self.q5 = real[:4], float(real[4])
            tracking = Tracking(c, self.SPEED, self.OMEGA, self.ACCEL, self.JERK, self.BRAKE)
            goal = c.copy()
            last = time.monotonic()
            while not self.stop_event.wait(self.PERIOD):
                now = time.monotonic()
                dt, last = min(0.3, now - last), now
                goal = self.aim(goal, c)
                c = tracking.step(goal, self.goal_velocity, dt)
                # the servos arrive later than commanded: command a bit ahead (never past the goal)
                ahead = self.SERVO_LAG * self.goal_velocity + np.clip(self.SERVO_LAG * (tracking.v - self.goal_velocity),
                                                                       -np.abs(goal - c), np.abs(goal - c))
                command = c + ahead
                self.settled = bool(np.abs(goal - c).max() < self.SETTLED and np.abs(tracking.v).max() < 5 * self.SETTLED)
                pulses = tuple(int(round(v)) for v in command)
                if pulses != sent:
                    self.node.send_servos(self.PERIOD * 1.5, tuple(zip((1, 2, 3, 4), pulses)))
                    sent = pulses
        except MotionError as e:
            self.end_reason = str(e)
        except Exception as e:
            self.end_reason = f'error: {e}'
            self.node.get_logger().error(f'Looking at the object failed: {e}')
        finally:
            self.joints.interrupt = None
            try:
                self.joints.resume({i + 1: v for i, v in enumerate(c)} if c is not None else {})
            finally:
                self.say('')
                self.on_end(self.end_reason or 'stopped')

    def aim(self, goal, current):
        """The servos 1 - 4 that centre the object, or `goal` (the old one) if that is not possible now."""
        follower = self.follower
        target, pose, K = follower.target, follower.pose, follower.K
        if target is None or pose is None or K is None:
            self.say('does not know where the object is, holds the arm')
            self.goal_velocity = np.zeros(4)
            return goal
        point = np.array(target.in_base(pose), float)
        if self.beyond:
            reach = max(1e-6, float(np.hypot(point[0], point[1])))
            point[:2] += point[:2] / reach * self.beyond
        point, waits = self.in_reach(point)
        q, error = geo.look_at(point, K, self.reference, start=current)
        distance = float(np.hypot(point[0], point[1]))
        self.goal_velocity = np.zeros(4)
        if error > self.MAX_ERROR:
            self.say(f'cannot aim at the object ({distance / 10:.0f} cm away): out of what the arm can turn to')
            return q if np.isfinite(error) and error < 3 * self.MAX_ERROR else goal
        reason = geo.collision(np.concatenate([q, [self.q5]]))
        if reason:
            self.say(f'cannot aim at the object ({distance / 10:.0f} cm away): the arm would touch {reason[8:]}')
            return goal
        self.say(f'looks at the object, {distance / 10:.0f} cm away')
        if not waits:
            self.goal_velocity = self.aim_velocity(point, q, K)
        return q

    def in_reach(self, point):
        """(point, False), or if that is farther aside than `widest`: (as far aside as that, True). Behind the robot it stays on its side."""
        aside = math.atan2(point[1], point[0])
        if self.widest is None or abs(aside) <= self.widest:
            self.side = math.copysign(1.0, aside)
            return point, False
        if not self.side or abs(aside) < math.pi - 0.5:
            self.side = math.copysign(1.0, aside)
        reach = float(np.hypot(point[0], point[1]))
        return np.array([reach * math.cos(self.widest), self.side * reach * math.sin(self.widest), point[2]]), True

    def aim_velocity(self, point, q, K):
        """How fast the servos have to move to keep the point centred while the robot drives and turns (from odometry)."""
        twist = getattr(self.follower, 'twist', None)
        if twist is None:
            return np.zeros(4)
        vx, vy, wz = twist
        dx, dy, turn = vx * self.LEAD, vy * self.LEAD, wz * self.LEAD
        px, py = point[0] - dx, point[1] - dy
        ahead = np.array([math.cos(turn) * px + math.sin(turn) * py, -math.sin(turn) * px + math.cos(turn) * py, point[2]])
        q2, error = geo.look_at(ahead, K, self.reference, start=q)
        if error > self.MAX_ERROR:
            return np.zeros(4)
        return np.clip((q2 - q) / self.LEAD, -0.9 * self.SPEED, 0.9 * self.SPEED)

    def say(self, text):
        if text != self.text:
            self.text = text
            self.on_text(text)
