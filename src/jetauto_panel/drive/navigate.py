"""Speeds to get near a spot and face it, around obstacles ("Put down here", "Put into / behind"). Pure calculation: no ROS, nothing moves.

    navigator = Navigator()
    command = navigator.step(dt, pose, spot, points, lidar_age, now)    # drive/approach.py: Command

pose: (x, y, yaw) of the robot in the odom frame, spot: (x, y) there, points: lidar points (n, 2) in base_link; metres
and radians. It arrives with the spot where the camera looks in the imaging position (approach.GOAL), so that the arm
reaches it from there. With `face` the spot is the place where the robot itself shall stand, looking in that direction; it turns while it drives,
and `via` is a place it passes on the way without stopping.

A path is searched on a grid around the obstacles (plan_path), again twice a second. The obstacles are whatever points
are given; they are remembered for MEMORY seconds, so that they stay when the robot has turned away. A map could add its
occupied cells here. The robot turns to where it goes and drives forwards. With `face` it drives in any direction (Mecanum)
and turns towards `face` on the way, as "Grip Object" does (approach.turn_rate).
"""
import heapq
import math

import numpy as np

from jetauto_panel.drive import approach as ap

STAND = math.hypot(*ap.GOAL)             # m from the robot's middle to the spot at the end
STAND_BEARING = math.atan2(ap.GOAL[1], ap.GOAL[0])
RADIUS = 0.23                            # m the path keeps from obstacles if it can: the corners are at 0.21
TIGHT_RADIUS = 0.16                      # m otherwise: the sides are at 0.14, the front at 0.16
CELL = 0.05                              # m, grid of the path search
MARGIN = 1.0                             # m the grid reaches beyond robot and spot
MEMORY = 4.0                             # s an obstacle is remembered
SPOT_FREE = 0.06                         # m: a lidar point this near the spot means something stands there
LIMITS = ap.Limits()                     # driving stops only if the body plus `margin` would hit something
STANDS_ON = 0.02                         # m: what is this near to the body when it sets off is no obstacle for the way, else it could not get away


def plan_path(start, spot, obstacles, stand=STAND, radius=RADIUS, cell=CELL):
    """Points from `start` to a free place `stand` away from `spot` (A* on a grid), or None if there is no way."""
    start, spot = np.asarray(start, float), np.asarray(spot, float)
    obstacles = np.asarray(obstacles, float).reshape(-1, 2)
    low = np.minimum(start, spot) - MARGIN
    size = tuple(((np.maximum(start, spot) + MARGIN - low) / cell).astype(int) + 1)
    xs, ys = (low[i] + cell * np.arange(size[i]) for i in (0, 1))

    blocked = np.zeros(size, bool)
    reach = int(radius / cell) + 1
    for point in obstacles:
        i, j = np.round((point - low) / cell).astype(int)
        i0, i1, j0, j1 = max(0, i - reach), min(size[0], i + reach + 1), max(0, j - reach), min(size[1], j + reach + 1)
        if i0 < i1 and j0 < j1:
            blocked[i0:i1, j0:j1] |= np.hypot(xs[i0:i1, None] - point[0], ys[None, j0:j1] - point[1]) < radius
    to_spot = np.hypot(xs[:, None] - spot[0], ys[None, :] - spot[1])
    goal = (np.abs(to_spot - stand) <= cell) & ~blocked
    if not goal.any():
        return None

    first = tuple(int(v) for v in np.round((start - low) / cell))
    came, cost = {first: None}, {first: 0.0}
    queue = [(0.0, first)]
    steps = [(di, dj, math.hypot(di, dj)) for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj]
    while queue:
        _, at = heapq.heappop(queue)
        if goal[at]:
            path = []
            while at is not None:
                path.append((float(xs[at[0]]), float(ys[at[1]])))
                at = came[at]
            return path[::-1]
        for di, dj, length in steps:
            i, j = at[0] + di, at[1] + dj
            if not (0 <= i < size[0] and 0 <= j < size[1]):
                continue
            # where the robot already is counts as free, even close to something
            if blocked[i, j] and math.hypot(xs[i] - start[0], ys[j] - start[1]) > 0.08:
                continue
            total = cost[at] + length
            if total < cost.get((i, j), math.inf):
                cost[(i, j)], came[(i, j)] = total, at
                heapq.heappush(queue, (total + max(0.0, to_spot[i, j] - stand) / cell, (i, j)))
    return None


def to_odom(points, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return np.asarray(points, float).reshape(-1, 2) @ np.array([[c, s], [-s, c]]) + pose[:2]


def to_base(points, pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return (np.asarray(points, float).reshape(-1, 2) - pose[:2]) @ np.array([[c, -s], [s, c]])


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Navigator:
    PLAN = 0.5           # s between two path searches
    AHEAD = 0.15         # m: it heads for the point of the path this far ahead
    FINAL = 0.45         # m from the spot: straight at it, if the way is free
    PASSED = 0.06        # m from `via` and
    PASSED_ANGLE = 0.15  # rad from `face`: passed
    IN_VIEW = math.radians(95)      # it turns until the way lies this near to straight ahead (`looks`): sideways is fine
    SEEN = math.radians(105)        # the lidar sees 110 deg to each side
    STANDING = 1.3       # times: turning until the way is in view counts more than the rest, which it does partly while it drives
    TURNS_BACK = 0.10    # m before the end it turns to `face`
    LOOKS_BACK = 0.40    # m, the same before `via`: it measures the container from there on, turning it cannot
    BLIND = 0.08         # m/s backwards where the lidar has not looked:
    SHORT_BACK = 0.10    # m at most, from further it turns first and stands meanwhile. Unless there is no room to turn
    ASIDE = 20, -20, 40, -40, 60, -60, 80, -80          # degrees from where it wants to go: past something, with `looks`
    BLOCKED = 3.0        # s without a way until it gives up,
    BLOCKED_SHORT = 1.0  # and with `looks`: Nav2 goes on then
    WIDER = 3.0          # s it only takes ways with RADIUS, after one was too tight for the body
    PROGRESS = 15.0      # s without getting 5 cm nearer (along the path) until it gives up,
    PROGRESS_SHORT = 3.0 # with `looks`: close to something it may be too slow for the wheels to turn

    def __init__(self, limits=LIMITS, object_at=None, face=None, known=(), via=None, always=(), near=0.025, looks=False):
        """object_at: (x, y) in odom of an object the robot drives to; the lidar points of it are no obstacle.
        face: yaw in odom to stand with, at the spot itself. known: (n, 2) obstacles in odom the lidar may not see,
        until it has passed `via`: (x, y) in odom, None as soon as it is passed. always: the same, also after that.
        near: m from the spot that are near enough. looks: backwards it turns first, so that the lidar sees the way."""
        self.always, self.near, self.looks = np.asarray(always, float).reshape(-1, 2), near, looks
        self.way_seen, self.thing = False, None            # thing: (n, 2) in odom, only the body must not touch it
        self.around = None                            # (n, 2) in odom: the obstacles at the last step
        self.beside = None                            # (n, 2) in odom, of `always`: so near when it set off, only the body must not touch it
        self.via, self.hold = via, False              # hold: does not end, although it has arrived
        self.backs_off = False                        # until `via`: straight back there, and slow enough to go on in any direction
        self.limits, self.object_at, self.face = limits, object_at, face
        self.known = np.asarray(known, float).reshape(-1, 2)
        self.stand = STAND if face is None else 0.0
        self.x, self.y = ap.Axis(limits.a_max, limits.jerk), ap.Axis(limits.a_max, limits.jerk)
        self.w = ap.Axis(limits.aw_max, limits.jerk_w)
        self.seen = {}                # (cell x, cell y) in odom -> (point, time)
        self.path, self.planned = None, -math.inf
        self.blocked = self.settled = self.passing = 0.0        # s, passing: it goes sideways past something
        self.wider = -math.inf        # until then only wide ways
        self.patience = self.BLOCKED_SHORT if looks else self.BLOCKED
        self.best, self.best_time, self.best_yaw = math.inf, None, None

    def end(self, text, ok=False):
        for axis in (self.x, self.y, self.w):
            axis.stop_now()
        return ap.Command(0.0, 0.0, 0.0, text, True, ok)

    def obstacles(self, pose, points, now):
        for point in to_odom(ap.without_robot(points), pose):
            self.seen[tuple(np.round(point / CELL).astype(int))] = (point, now)
        self.seen = {k: v for k, v in self.seen.items() if now - v[1] <= MEMORY}
        seen = np.array([v[0] for v in self.seen.values()]).reshape(-1, 2)
        if self.object_at is not None and len(seen):
            seen = seen[np.hypot(*(seen - self.object_at).T) >= SPOT_FREE]
        return np.vstack([seen, self.known, self.always])

    def step(self, dt, pose, spot, points, lidar_age, now):
        L = self.limits
        if points is None or lidar_age > L.lidar_max_age:
            return self.end('Stopped: no current lidar data')
        pose, spot = np.asarray(pose, float), np.asarray(spot, float)
        if self.via is not None and math.dist(self.via, pose[:2]) < self.PASSED and \
                abs(wrap(self.face - pose[2])) < self.PASSED_ANGLE:
            self.via, self.path, self.planned, self.known = None, None, -math.inf, self.known[:0]
            self.best, self.way_seen = math.inf, False
        after = 0.0
        if self.via is not None:
            after, spot = float(np.hypot(*(spot - self.via))), np.asarray(self.via, float)
        target = to_base(spot, pose)[0]
        distance, bearing = float(np.hypot(*target)), math.atan2(target[1], target[0])
        if distance > ap.MAX_DISTANCE:
            return self.end(f'Stopped: the spot is {distance:.1f} m away, more than {ap.MAX_DISTANCE:.0f} m')
        if self.beside is None:
            apart = ap.to_body(obstacles_base(self.always, pose))
            self.beside, self.always = self.always[(apart > 0) & (apart <= STANDS_ON)], self.always[apart > STANDS_ON]
        obstacles = self.obstacles(pose, points, now)
        if len(obstacles) and np.hypot(*(obstacles - spot).T).min() < SPOT_FREE:
            return self.end('Stopped: something stands at the spot')

        self.around = obstacles
        body = np.vstack([obstacles, self.beside] + [self.thing] * (self.thing is not None))
        error = distance - self.stand
        turn = wrap(bearing - STAND_BEARING) if self.face is None else wrap(self.face - pose[2])
        needs = TIGHT_RADIUS if self.face is None or abs(turn) < 0.2 else RADIUS
        if self.looks and needs < RADIUS:                       # diagonally the body is wider
            needs = min(RADIUS, max(needs, 0.02 + ap.FOOTPRINT['front'] * abs(math.sin(bearing)) +
                                    ap.FOOTPRINT['half_width'] * abs(math.cos(bearing))))
        wide = now < self.wider
        if wide:
            needs = RADIUS
        straight = (distance < self.FINAL or self.face is not None) and self.free_line(pose[:2], spot, obstacles, needs)
        if now - self.planned >= self.PLAN:
            self.planned = now
            self.path = plan_path(pose[:2], spot, obstacles, self.stand) or \
                (None if wide and not self.looks else plan_path(pose[:2], spot, obstacles, self.stand, TIGHT_RADIUS))
        if self.path is None and not straight and error > 0.03:
            self.blocked += dt
            self.settled = 0.0
            if self.blocked > self.patience:
                return self.end('Stopped: there is no free way to the spot')
            return self.command(dt, (0.0, 0.0), 0.0, 'No free way at the moment')

        near = self.near if straight or self.path is not None else 0.03        # as near as it gets
        remaining = max(0.0, error) if straight or self.path is None else \
            float(sum(math.dist(a, b) for a, b in zip(self.path, self.path[1:])))
        if self.best_time is None or remaining < self.best - min(0.05, self.best / 3):
            self.best, self.best_time = remaining, now
        if error > 0.03 and now - self.best_time > (self.PROGRESS_SHORT if self.looks else self.PROGRESS):
            return self.end('Stopped: it does not get nearer to the spot')

        velocity, spin, turns_first = [0.0, 0.0], 0.0, False
        if error <= near:                                       # near enough: only face the spot
            if abs(turn) > 0.08:
                spin = math.copysign(min(L.w_max, max(L.w_min, L.kp_w * abs(turn))), turn)
                if self.looks:                                  # fast: brakes in time
                    spin = ap.turn_rate(turn, 0.0, 0.0, 0.0, L)
        else:
            to_go = remaining + after
            if after and abs(turn) > self.PASSED_ANGLE:         # it has to stand right before it goes on
                to_go = remaining
            if self.via is not None and self.backs_off:         # it counts as passed a bit before `via`
                to_go = max(0.0, remaining - self.PASSED)
            speed = max(L.v_min, min(L.v_max, L.kp_v * to_go, math.sqrt(2 * L.brake_v * to_go)))
            if straight:
                heading, goal = turn, target
            else:
                carrot = self.carrot(pose[:2])
                goal = to_base(carrot, pose)[0]
                heading = math.atan2(goal[1], goal[0])
            if self.face is not None:          # turns towards it on the way, done when it arrives (at `via`)
                heading, to_done = turn, error - self.PASSED
                if self.looks and not (self.via is not None and self.backs_off):
                    way = math.atan2(goal[1], goal[0])
                    turns_back = self.TURNS_BACK if self.via is None else self.LOOKS_BACK
                    # The way bends back. Not on the last bit: there it turns to `face`, away from the way. It swung to and fro there
                    if self.way_seen and abs(way) > self.SEEN and remaining > turns_back:
                        self.way_seen = False
                    self.way_seen |= abs(way) <= self.SEEN
                    if remaining > (turns_back if self.way_seen else self.SHORT_BACK):
                        # towards `face`, but the lidar has to see the way
                        (heading, face), to_done = self.turns_least(turn, way), 0.0
                        if self.way_seen and heading * face < 0 and abs(way) <= self.SEEN:      # not back for the jitter of the way
                            heading = 0.0
                        elif self.way_seen:           # nor further than the spot stays in view: a way around something bends back to it
                            heading = float(np.clip(heading, min(0.0, bearing - self.IN_VIEW), max(0.0, bearing + self.IN_VIEW)))
                        turns_first = not self.way_seen
                    if not self.way_seen:
                        speed = min(speed, self.BLIND)
                if abs(heading) > 0.08:
                    spin = ap.turn_rate(heading, to_done, speed, math.hypot(self.x.v, self.y.v), L)
            elif abs(heading) > 0.08:
                spin = math.copysign(min(L.w_max, max(L.w_min, L.kp_w * abs(heading))), heading)
            cannot_turn = spin != 0.0 and not ap.turn_is_free(obstacles_base(body, pose), spin * 2 * L.delay, L)
            if cannot_turn:                                     # it drives sideways as well
                spin = 0.0
            if turns_first and not cannot_turn:
                if self.best_yaw is None or abs(wrap(pose[2] - self.best_yaw)) > 0.05:          # it turns: that is progress, too
                    self.best_yaw, self.best_time = pose[2], now
            elif self.face is not None or abs(heading) <= 0.5 or cannot_turn:      # else: first turn towards it, then drive
                unit = goal / max(1e-9, np.hypot(*goal))
                velocity = [float(speed * unit[0]), float(speed * unit[1])]

        text = f'Driving: {(max(0.0, error) + after) * 100:.0f} cm to go' + ('' if straight else ', around obstacles')
        pushing, passes = math.hypot(*velocity), False
        if pushing > 0:
            free, hit = ap.clearance(obstacles_base(body, pose), velocity, None, L)
            allowed = ap.stopping_speed(free - L.stop_gap, L)
            tight = free <= L.stop_gap or allowed < L.v_min * 0.5
            # below v_min the wheels hardly turn: it stood there for 4 s
            past = self.past(body, pose, velocity) if self.looks and (tight or allowed < min(L.v_min, pushing)) else None
            if tight or past is not None:
                if self.looks and not wide:                     # another way, at once
                    self.wider, self.planned = now + self.WIDER, -math.inf
                if past is not None:
                    velocity, passes = past, True
                else:
                    velocity = [0.0, 0.0]
                    self.x.stop_now()
                    self.y.stop_now()
                    self.blocked += dt
                    text = f'Blocked: something is {free * 100:.0f} cm ahead'
                if self.blocked > self.patience:
                    return self.end(f'Stopped: something is in the way, {free * 100:.0f} cm ahead')
            else:
                self.blocked = 0.0
                if allowed < pushing:
                    velocity = [v * allowed / pushing for v in velocity]

        self.passing = self.passing + dt if passes else 0.0
        if spin and error <= near and not ap.turn_is_free(obstacles_base(body, pose), spin * 2 * L.delay, L):
            spin = 0.0                                          # near enough: the arm turns there by itself
            if self.via is not None:                            # there it has to stand right. It stood for two minutes (2026-12-30)
                self.blocked += dt
                if self.blocked > self.patience:
                    return self.end('Stopped: no room to turn')
        rolls = self.looks and math.hypot(self.x.v, self.y.v) > L.v_min        # fast: it has not stopped yet
        if velocity == [0.0, 0.0] and spin == 0.0 and error <= near and not rolls:
            self.settled += dt
            if self.settled >= L.settle and not self.hold and self.via is None:
                return self.end('Arrived', ok=True)
        else:
            self.settled = 0.0
        return self.command(dt, velocity, spin, text)

    def turns_least(self, turn, way):
        """The turn (rad) after which `way` is in view, with the least turning in all until it faces where it should, `turn` from here, and
        how far that is from here on this way round. On 2026-12-30 it often turned the other way to the container: 4.6 instead of 2 rad."""
        ways = []
        for face in (turn - math.tau, turn, turn + math.tau):
            for w in (way - math.tau, way, way + math.tau):
                there = float(np.clip(face, w - self.IN_VIEW, w + self.IN_VIEW))
                ways.append((self.STANDING * abs(there) + abs(face - there), there, face))
        return min(ways)[1:]

    def past(self, body, pose, velocity):
        """The speed that leads past what a corner of the robot would hit, sideways, None if none does. It turns on meanwhile."""
        points, L = obstacles_base(body, pose), self.limits
        for degrees in self.ASIDE:
            c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
            way = np.array([c * velocity[0] - s * velocity[1], s * velocity[0] + c * velocity[1]])
            allowed = min(math.hypot(*velocity), ap.stopping_speed(ap.clearance(points, way, None, L)[0] - L.stop_gap, L))
            if allowed >= L.v_min:
                return [float(v) for v in way * allowed / np.hypot(*way)]
        return None

    def command(self, dt, velocity, spin, text):
        ap.kick(self.x, self.y, velocity[0], velocity[1], self.limits.v_min)
        return ap.Command(self.x.step(velocity[0], dt), self.y.step(velocity[1], dt), self.w.step(spin, dt), text)

    def carrot(self, position):
        path = self.path
        nearest = min(range(len(path)), key=lambda i: math.dist(path[i], position))
        for point in path[nearest:]:
            if math.dist(point, position) >= self.AHEAD:
                return point
        return path[-1]

    def free_line(self, start, spot, obstacles, radius):
        """Can the robot go straight towards the spot until it stands before it? Turning on the way needs RADIUS."""
        way = spot - start
        length = max(0.0, float(np.hypot(*way)) - self.stand)
        if not len(obstacles) or length == 0.0:
            return True
        unit = way / np.hypot(*way)
        along = np.clip((obstacles - start) @ unit, 0.0, length)
        return bool(np.hypot(*(obstacles - start - along[:, None] * unit).T).min() > radius)


def obstacles_base(obstacles, pose):
    return to_base(obstacles, pose) if len(obstacles) else obstacles
