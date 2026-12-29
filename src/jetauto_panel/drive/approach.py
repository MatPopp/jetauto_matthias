#!/usr/bin/env python3
# encoding: utf-8
"""Drive speeds for "Move Here": drive towards an object until it is where the gripper can grip it from the imaging
position (1 cm nearer than where the camera looks). (Pure calculation: no ROS and no robot motion in here, so it can
be simulated.)

Everything is in the robot's frame `base_link`, metres and radians: x forward, y left, rotation counter-clockwise.

    approach = Approach()
    command = approach.step(dt, target_xy, seen, lost_for, lidar_points, lidar_age)
    # command.vx, vy, wz: send to /controller/cmd_vel; command.done / command.ok / command.text

Rules:
- the robot drives straight towards the object and turns to face it at the same time (mecanum), the turn is done
  when half of the distance is covered, until the object is GOAL away (where the imaging position looks)
- speed is limited, and so are acceleration and jerk (smooth start and stop); slower close to the goal and while the
  object is not seen
- lidar: if something (except the object itself) is in the way, it stops; the speed is always so low that it can
  stop before it. It does not drive around obstacles. The lidar cannot see low things (below its plane) or behind.
- the chassis follows its commands about 0.2 s late, and its wheels ignore speeds below about 4 cm/s (measured). So
  the speeds are chosen for where the robot will be when it has done what was already commanded (otherwise it swings
  back and forth around the goal), and corrections that small are not tried: the gripper reaches objects from 18 to
  27 cm ahead, the arm does the rest
- it never drives backwards (the lidar does not look there): an object that is already closer than the goal ends it
"""
import math
from dataclasses import dataclass, field

import numpy as np

IMAGING_SPOT = (0.222, 0.012)        # m: where the camera looks in the imaging position (on the floor, seen from base_link)
SHORTFALL = 0.01                     # m: the object ends this much nearer than that, the gripper then comes down onto it
_length = math.hypot(*IMAGING_SPOT)
GOAL = (IMAGING_SPOT[0] * (1 - SHORTFALL / _length), IMAGING_SPOT[1] * (1 - SHORTFALL / _length))
LIDAR_POSITION = 0.048               # m: the lidar sits this far ahead of base_link and looks backwards (turned 180 degrees)
FOOTPRINT = dict(front=0.16, back=0.16, half_width=0.14)       # m: robot body around base_link, with wheels
MAX_DISTANCE = 3.0                   # m: further than this is not tried


@dataclass
class Limits:
    v_max: float = 0.15              # m/s (0.20 was too fast: the camera lost the object)
    a_max: float = 0.35              # m/s2
    jerk: float = 1.5                # m/s3
    w_max: float = 0.45              # rad/s (0.6 was too fast)
    aw_max: float = 1.5              # rad/s2
    jerk_w: float = 6.0              # rad/s3
    v_min: float = 0.05              # m/s: slower does not move the robot reliably
    w_min: float = 0.28              # rad/s: the same for turning on the spot (wheels at 5 cm/s)
    delay: float = 0.30              # s: the chassis does what was commanded this long ago
    kp_v: float = 3.0                # 1/s
    kp_w: float = 2.5                # 1/s
    brake_v: float = 0.20            # m/s2: braking towards the goal (gentler than a_max, so that the ramp can follow)
    brake_w: float = 0.7             # rad/s2
    brake: float = 0.3               # m/s2: used to choose a speed from which the robot can stop in front of an obstacle
    tolerance: float = 0.02          # m: closer to the goal is not corrected
    tolerance_angle: float = 0.09    # rad: 2 cm to the side at the goal, the arm turns there by itself
    on_goal: float = 0.3             # a correction ends when this share of the tolerance is left
    too_close: float = 0.03          # m: object nearer than the goal by this much: it does not back up
    settle: float = 0.30             # s in the tolerance with speed 0 until arrived (longer than `delay`)
    margin: float = 0.01             # m around the body that must stay free
    stop_gap: float = 0.0            # m: it wants to stand this far before the margin
    ignore_radius: float = 0.18      # m around the object: lidar points there belong to the object
    blocked_time: float = 1.0        # s standing in front of an obstacle until it gives up
    lost_slow: float = 0.5           # speed factor while the object is not seen
    lost_limit: float = 3.0          # s without seeing it until it gives up
    blind: float = 0.30              # m to go when it was last seen: from there on odometry is good enough to finish
    blind_limit: float = 10.0        # s without seeing it until it gives up there, too
    lidar_max_age: float = 0.5       # s


@dataclass
class Command:
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    text: str = ''
    done: bool = False
    ok: bool = False                 # done and arrived


class Axis:
    """One velocity with limited acceleration and jerk."""

    def __init__(self, a_max, jerk):
        self.v = self.a = 0.0
        self.a_max, self.jerk = a_max, jerk

    def step(self, wanted, dt):
        # as fast as the acceleration can be taken back in time with the limited jerk: no overshoot
        error = wanted - self.v
        wanted_a = min(10.0 * abs(error), 0.8 * math.sqrt(2 * self.jerk * abs(error)), self.a_max)
        wanted_a = math.copysign(wanted_a, error)
        self.a += float(np.clip(wanted_a - self.a, -self.jerk * dt, self.jerk * dt))
        self.v += self.a * dt
        return self.v

    def stop_now(self):
        self.v = self.a = 0.0


def turn_rate(turn_left, to_done, speed, moving, limits):
    """rad/s to turn by `turn_left` while driving: spread so that it is done after `to_done` m of the way.
    speed: what is wanted now, moving: how fast it is already (m/s). Standing, it turns as fast as it may."""
    L = limits
    spin = min(L.w_max, L.kp_w * abs(turn_left), math.sqrt(2 * L.brake_w * abs(turn_left)))
    if speed > 0 and to_done > 0.02:
        spin = min(spin, abs(turn_left) * max(moving, 0.5 * speed) / to_done)
    if speed == 0:                  # while it drives, the wheels turn anyway
        spin = max(spin, L.w_min)
    return math.copysign(spin, turn_left)


def kick(x, y, vx, vy, v_min):
    """The chassis does not move below about 4 cm/s: from standing, the axes do not wait for the ramp to get there."""
    push = math.hypot(vx, vy)
    if push > 0.005 and math.hypot(x.v, y.v) < 0.005:
        x.v, y.v = vx * min(v_min, push) / push, vy * min(v_min, push) / push


def lidar_points(ranges, angle_min, angle_increment, range_min=0.1, range_max=4.0):
    """Points (n, 2) of a LaserScan in base_link. The lidar looks backwards: its angle 0 points to the rear."""
    ranges = np.asarray(ranges, float)
    angles = angle_min + angle_increment * np.arange(len(ranges))
    good = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
    r, a = ranges[good], angles[good]
    return np.stack([LIDAR_POSITION - r * np.cos(a), -r * np.sin(a)], 1)


def of_robot(points):
    """Which of the lidar points (n, 2) are the robot itself."""
    return (np.abs(points[:, 0]) <= 0.15) & (np.abs(points[:, 1]) <= 0.13)


def without_robot(points):
    """The lidar points (n, 2) that are not the robot itself."""
    points = np.asarray(points, float).reshape(-1, 2)
    return points[~of_robot(points)]


TOUCHES = 0.03                       # m: so deep inside the outline of the robot something it touches may seem to be
LIDAR_HEIGHT = 107.0                 # mm: the plane of the lidar in base_link
ARM_BAND = 40.0                      # mm above and below that plane: parts of the arm there may be seen,
ARM_AROUND = 0.045                   # m around them lidar points are the arm's (it moves between scan and servo reading)


def of_arm(points, arm):
    """Which of the lidar points (n, 2) are the robot's own arm or what it holds. arm: points (m, 3) on them, base_link, mm."""
    found = np.zeros(len(points), bool)
    seen = arm[np.abs(arm[:, 2] - LIDAR_HEIGHT) < ARM_BAND, :2] / 1000.0
    if not len(seen) or not len(points):
        return found
    near = np.nonzero(np.hypot(*points.T) < np.hypot(*seen.T).max() + ARM_AROUND)[0]
    apart = np.hypot(*(points[near, None] - seen[None]).transpose(2, 0, 1)).min(1) if len(near) else np.zeros(0)
    found[near[apart < ARM_AROUND]] = True
    return found


def without_arm(points, arm):
    """The lidar points (n, 2) that are not the arm or what it holds (of_arm())."""
    points = np.asarray(points, float).reshape(-1, 2)
    return points[~of_arm(points, arm)]


def stopping_speed(free, limits):
    """The speed (m/s) from which the robot still stops within `free` m, although it reacts late: the chassis after
    `delay` and the speed ramp after about as long again."""
    brake = 0.5 * limits.brake
    late = brake * 2 * limits.delay
    return math.sqrt(late * late + 2 * brake * max(0.0, free)) - late


def to_body(points):
    """Distance (m) of points (n, 2, base_link) to the body of the robot, 0 = inside it."""
    f, b, h = FOOTPRINT['front'], FOOTPRINT['back'], FOOTPRINT['half_width']
    return np.hypot(np.maximum(np.maximum(points[:, 0] - f, -b - points[:, 0]), 0.0),
                    np.maximum(np.abs(points[:, 1]) - h, 0.0))


def turn_is_free(points, angle, limits):
    """Can the robot turn by `angle` (rad) without a corner getting within the margin around something?"""
    points = np.asarray(points, float).reshape(-1, 2)
    if not len(points):
        return True
    before = to_body(points)
    for share in (0.25, 0.5, 0.75, 1.0):
        c, s = math.cos(angle * share), math.sin(angle * share)
        after = to_body(points @ np.array([[c, -s], [s, c]]))        # the points as seen after turning
        if ((after < limits.margin) & (after < before - 1e-4)).any():
            return False
    return True


def clearance(points, direction, ignore=None, limits=Limits(), reach=1.0):
    """How far (m) the robot can still move along `direction` before something touches the margin around its body.

    ignore: (x, y) of the object that is approached; lidar points near it are not obstacles.
    Returns (distance, point that blocks) or (reach, None).
    """
    points = np.asarray(points, float).reshape(-1, 2)
    if ignore is not None and len(points):
        points = points[np.hypot(points[:, 0] - ignore[0], points[:, 1] - ignore[1]) > limits.ignore_radius]
    if not len(points):
        return reach, None
    u = np.asarray(direction, float)
    u = u / max(1e-9, np.linalg.norm(u))
    f, b, h, m = FOOTPRINT['front'], FOOTPRINT['back'], FOOTPRINT['half_width'], limits.margin
    def within(p):
        return (p[:, 0] > -b - m) & (p[:, 0] < f + m) & (np.abs(p[:, 1]) < h + m)

    # What is within the margin already (a wall beside it) only blocks if this way leads towards it
    near = within(points) & (to_body(points - 0.005 * u) >= to_body(points)) & (to_body(points) > 0)
    # Touched, or seen a bit too near: not in the way either if the robot leaves it at once. It could not back off from a container
    left = (to_body(points) == 0) & (to_body(points - TOUCHES * u) > 0)
    points = points[~near & ~left]
    if not len(points):
        return reach, None
    for s in np.arange(0.0, reach + 1e-9, 0.005):
        inside = within(points - s * u)
        if inside.any():
            return float(s), tuple(points[np.argmax(inside)])
    return reach, None


class Approach:
    def __init__(self, limits=None):
        self.limits = limits or Limits()
        L = self.limits
        self.x, self.y = Axis(L.a_max, L.jerk), Axis(L.a_max, L.jerk)
        self.w = Axis(L.aw_max, L.jerk_w)
        self.settled = 0.0
        self.blocked = 0.0
        self.finished = False
        self.sent = []                   # (dt, vx, vy, wz) of the last `delay` seconds: commanded, but not done yet
        self.driving = self.turning = False
        self.lost_at = None              # distance to go when the object was last seen, while it is not seen
        self.half = None                 # distance to go at which the turn should be done (half of the first one)

    def stop_axes(self):
        for axis in (self.x, self.y, self.w):
            axis.stop_now()

    def end(self, text, ok=False):
        self.stop_axes()
        self.finished = True
        return Command(0.0, 0.0, 0.0, text, True, ok)

    def step(self, dt, target, seen=True, lost_for=0.0, points=None, lidar_age=0.0):
        """One cycle. target: (x, y) of the object in base_link in m, or None if its place is not known."""
        L = self.limits
        if self.finished:
            return Command(done=True)
        if target is None:
            return self.end('Stopped: the position of the object is not known')
        if points is None or lidar_age > L.lidar_max_age:
            return self.end('Stopped: no current lidar data')
        tx, ty = target
        distance, bearing = math.hypot(tx, ty), math.atan2(ty, tx)
        goal_distance, goal_bearing = math.hypot(*GOAL), math.atan2(GOAL[1], GOAL[0])
        error, turn = distance - goal_distance, bearing - goal_bearing
        if seen:
            self.lost_at = None
        elif self.lost_at is None:
            self.lost_at = error
        blind = self.lost_at is not None and self.lost_at <= L.blind
        limit = L.blind_limit if blind else L.lost_limit
        if lost_for > limit:
            return self.end(f'Stopped: the object was not seen for {limit:.0f} s')
        if distance > MAX_DISTANCE:
            return self.end(f'Stopped: the object is {distance:.1f} m away, more than {MAX_DISTANCE:.0f} m')
        if error < -L.too_close:
            return self.end(f'The object is already {-error * 100:.0f} cm nearer than the goal. '
                            f'Back off by hand and try again (it does not drive backwards)')

        # Where it will be when everything is done that was commanded: from there on the new speeds count
        coming = np.sum([np.multiply(c[1:], c[0]) for c in self.sent], 0) if self.sent else np.zeros(3)
        left = error - float(coming[0] * tx + coming[1] * ty) / distance
        turn_left = turn - float(coming[2])
        self.driving = left > (L.tolerance * L.on_goal if self.driving else L.tolerance)
        self.turning = abs(turn_left) > L.tolerance_angle * (L.on_goal if self.turning else 1.0)

        # wanted speeds: it drives straight at the object from the start and turns at the same time. The turn is
        # spread so that the robot faces the object when half of the way is done: the turn rate is the angle left
        # divided by the distance left to the half point, times the speed.
        if self.half is None:
            self.half = error / 2
        speed = 0.0
        if self.driving:
            speed = min(L.v_max, L.kp_v * left, math.sqrt(2 * L.brake_v * left))
            speed = max(speed, L.v_min)
        spin = 0.0
        if self.turning:
            spin = turn_rate(turn_left, left - self.half, speed, math.hypot(self.x.v, self.y.v), L)
        if not seen:
            speed *= L.lost_slow
            spin *= L.lost_slow
        stuck = False
        if spin:
            others = np.asarray(points, float).reshape(-1, 2)
            others = others[np.hypot(others[:, 0] - tx, others[:, 1] - ty) > L.ignore_radius]
            if not turn_is_free(others, spin * 2 * L.delay, L):
                spin, stuck = 0.0, speed == 0
        unit = (tx / distance, ty / distance)
        wanted = [speed * unit[0], speed * unit[1], spin]

        # lidar: slow down for what is in the way, stop in front of it
        text = ''
        if speed > 0:
            free, hit = clearance(points, unit, (tx, ty), L)
            allowed = stopping_speed(free - L.stop_gap, L)
            if free <= L.stop_gap or allowed < min(speed, L.v_min) * 0.5:
                if free < 0.01:                    # touching the margin: stop at once
                    self.stop_axes()
                wanted[0] = wanted[1] = 0.0
                self.blocked += dt
                text = f'Blocked: something is {free * 100:.0f} cm ahead of the robot'
                if self.blocked > L.blocked_time:
                    return self.end(f'Stopped: something is in the way, {max(0.0, free) * 100:.0f} cm '
                                    f'ahead, at x {hit[0] * 100:.0f} cm, y {hit[1] * 100:.0f} cm')
            else:
                self.blocked = 0.0
                if allowed < speed:
                    scale = allowed / speed
                    wanted[0], wanted[1] = wanted[0] * scale, wanted[1] * scale
                    text = f'Slowing down: something is {free * 100:.0f} cm ahead'
        elif stuck:
            self.blocked += dt
            text = 'Blocked: something is beside the robot, it cannot turn'
            if self.blocked > L.blocked_time:
                return self.end('Stopped: something is in the way of turning')
        else:
            self.blocked = 0.0

        kick(self.x, self.y, wanted[0], wanted[1], L.v_min)
        vx, vy, wz = self.x.step(wanted[0], dt), self.y.step(wanted[1], dt), self.w.step(wanted[2], dt)
        self.sent.append((dt, vx, vy, wz))
        while sum(c[0] for c in self.sent[1:]) >= L.delay:
            self.sent.pop(0)

        if speed == 0.0 and spin == 0.0:
            self.settled += dt
            if self.settled >= L.settle and max(abs(vx), abs(vy), abs(wz)) < 0.01:
                return self.end('Arrived', ok=True)
        else:
            self.settled = 0.0
        return Command(vx, vy, wz, text or f'Driving: {error * 100:.0f} cm to go, '
                                           f'{math.degrees(turn):+.0f} deg to turn' +
                                           ('' if seen else ', object not seen, by odometry' if blind else ', object not seen'))
