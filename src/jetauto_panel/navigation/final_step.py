"""The last bit of "Move to pose": straight onto the pose. (Pure calculation: no ROS, so it can be simulated.)

Nav2 calls a pose reached within 8 cm and keeps its distance from obstacles. From close by, this drives straight at the
pose and turns at the same time, proportional to what is left, until it is 2 cm and a few degrees from it. The speeds
go through the relay (nav_relay.py) like Nav2's, which stops before what the lidar sees.
"""
import math

import numpy as np

from jetauto_panel.drive import approach as ap

CLOSE = 0.30              # m: from this near on it takes over
CLOSE_IF_STUCK = 0.60     # m: if Nav2 has given up, from this near, and only forwards or sideways (the lidar sees that)
PATH_FACTOR = 1.3         # Nav2's path may be this much longer than the straight way, else there is something between
TOLERANCE = 0.02          # m
TOLERANCE_YAW = 0.07      # rad
ARRIVED_WITHIN = 0.03     # m, measured when it has stopped
ARRIVED_YAW = 0.10        # rad
V_MAX = 0.10              # m/s
W_MAX = 0.6               # rad/s
KP, KP_YAW = 1.5, 1.5     # 1/s
DELAY = 0.30              # s: the chassis does what was commanded this long ago
SETTLE = 0.4              # s standing before the place counts
PATIENCE = 3.0            # s without coming nearer: given up


def offset(robot, goal):
    """(x, y) of the goal as the robot sees it, m, and the angle left to turn. robot, goal: (x, y, yaw) in the map."""
    dx, dy = goal[0] - robot[0], goal[1] - robot[1]
    c, s = math.cos(robot[2]), math.sin(robot[2])
    return (c * dx + s * dy, -s * dx + c * dy), math.remainder(goal[2] - robot[2], math.tau)


def can_take_over(robot, goal, points, path_length, stuck=False):
    """May it drive straight from here? points: of the lidar (n, 2) in base_link without the robot. path_length: m of
    Nav2's path, None if there is none. stuck: Nav2 has given up."""
    (x, y), _ = offset(robot, goal)
    distance = math.hypot(x, y)
    if stuck:
        if distance > CLOSE_IF_STUCK or (distance > CLOSE and x < -0.17 * distance):
            return False
    elif distance > CLOSE or path_length is None or path_length > max(distance * PATH_FACTOR, distance + 0.05):
        return False
    if distance <= TOLERANCE:
        return True
    free, _ = ap.clearance(points, (x, y), reach=distance)
    return free >= distance - 0.01


class FinalStep:
    def __init__(self, goal):
        self.goal = goal
        self.sent = []                 # (dt, vx, vy, wz) of the last DELAY seconds: commanded, not done yet
        self.standing = self.since_better = 0.0
        self.best = math.inf
        self.done = self.ok = False
        self.left = None               # m, as measured

    def step(self, dt, robot):
        """robot: (x, y, yaw) in the map. Returns (vx, vy, wz); then `done` and `ok`."""
        (x, y), turn = offset(robot, self.goal)
        self.left = math.hypot(x, y)
        coming = np.sum([np.multiply(c[1:], c[0]) for c in self.sent], 0) if self.sent else np.zeros(3)
        bx, by, rest = x - coming[0], y - coming[1], turn - coming[2]
        distance = math.hypot(bx, by)
        vx = vy = wz = 0.0
        if distance > TOLERANCE:
            speed = min(V_MAX, max(ap.Limits.v_min, KP * distance))
            vx, vy = speed * bx / distance, speed * by / distance
        if abs(rest) > TOLERANCE_YAW:
            wz = math.copysign(min(W_MAX, KP_YAW * abs(rest)), rest)
            if not vx and not vy:
                wz = math.copysign(max(abs(wz), ap.Limits.w_min), rest)

        error = self.left + 0.2 * abs(turn)
        if error < self.best - 0.005:
            self.best, self.since_better = error, 0.0
        else:
            self.since_better += dt
        there = self.left <= ARRIVED_WITHIN and abs(turn) <= ARRIVED_YAW
        self.standing = 0.0 if vx or vy or wz else self.standing + dt
        if there and self.standing >= SETTLE:
            self.done = self.ok = True
        elif self.since_better >= PATIENCE:
            self.done, self.ok = True, there
            vx = vy = wz = 0.0
        self.sent.append((dt, vx, vy, wz))
        while sum(c[0] for c in self.sent[1:]) >= DELAY:
            self.sent.pop(0)
        return float(vx), float(vy), float(wz)
