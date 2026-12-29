"""Where a box stands, from what the lidar sees of its walls. (No ROS in here.)

The camera measures the size of a box, the lidar its place: it hits the walls directly, 13 cm above the floor. Lengths in m, in the frame in
which the camera sees (base_link of arm/geometry.py).
"""
import math

import numpy as np

# The lidar in that frame: x, y, turn. As in the model of the robot (0.048, 0, 180 deg) it saw both boxes of recordings/boxes/run_1230_0157
# 9 mm further forward, 21 mm further left at the robot, and all turned by -3.0 deg. The lidar agrees with the odometry within 0.5 deg, so it is
# the arm with the camera that is turned; that stays as it is, since gripping was calibrated with it
MOUNT = 0.0388, -0.0186, math.pi + math.radians(3.0)
LATE = 0.018               # s, the stamp of a scan comes so much later than the odometry (recordings/boxes/run_1230_0157)
LOWEST = 0.15              # m, a lower box may be under the beams
AROUND = 0.08              # m around the box: these points may belong to it
POINTS, ON_A_SIDE = 8, 4   # at least so many, and so many on a side that counts as seen
CLOSE, FITS = 0.02, 0.006  # m from the walls: they count while fitting; median afterwards, else it is something else
PULL = 0.10, 0.12          # m, rad: how far it is trusted to be from where the camera sees it
WEAK = 0.02                # weight of that against the points


def _turn(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s], [s, c]])


def points(ranges, angle_min, step, longest=3.0):
    """(n, 2) of a scan."""
    r = np.array([math.nan if v is None else v for v in ranges], float)
    ok = np.isfinite(r) & (r > 0.05) & (r < longest)
    a = angle_min + step * np.flatnonzero(ok)
    return np.c_[r[ok] * np.cos(a), r[ok] * np.sin(a)] @ _turn(MOUNT[2]).T + MOUNT[:2]


def fit(seen, center, turn, size):
    """((x, y), turn, how many sides were hit) of a box of this size (along its turn, across), None if the points do not fit it.
    center, turn: as the camera sees it. With one side hit, the place along it stays that of the camera."""
    half = np.array(size, float) / 2
    near = np.asarray(seen, float).reshape(-1, 2)
    near = near[(np.abs((near - center) @ _turn(turn)) < half + AROUND).all(1)]
    if len(near) < POINTS:
        return None

    def apart(x):
        d = np.abs((near - x[:2]) @ _turn(x[2])) - half
        return np.where((d > 0).all(1), np.hypot(*np.maximum(d, 0).T), d.max(1)), d

    start = np.array([*center, turn], float)
    x, held = start.copy(), np.diag([1 / PULL[0] ** 2] * 2 + [1 / PULL[1] ** 2]) * WEAK ** 2
    for _ in range(15):
        r, _ = apart(x)
        used = np.abs(r) < max(CLOSE, 2 * np.median(np.abs(r)))
        if used.sum() < POINTS - 2:
            return None
        slope = np.array([(apart(x + e)[0] - r) / 1e-4 for e in np.eye(3) * 1e-4]).T
        weight = used / (1 + (r / 0.01) ** 2)
        step = np.linalg.solve(slope.T @ (slope * weight[:, None]) + held, slope.T @ (weight * r) + held @ (x - start))
        x -= step
        if np.abs(step).max() < 1e-5:
            break
    r, d = apart(x)
    if np.median(np.abs(r)) > FITS or math.dist(x[:2], center) > PULL[0] or abs(x[2] - turn) > 2 * PULL[1]:
        return None
    sides = sum(np.count_nonzero((np.abs(d[:, i]) < 0.015) & (d[:, 1 - i] < 0.01)) >= ON_A_SIDE for i in (0, 1))
    return (tuple(x[:2]), float(x[2]), sides) if sides else None
