"""Where is the robot in a saved map? Compares one lidar scan with the walls, at every free place and in every
direction. (Pure calculation: no ROS.)

    found = locate(grid, resolution, origin, points)     # points: (n, 2) of the lidar in base_link, m
    found.pose (x, y, yaw), found.score, found.sure

The score of a place is the share of the lidar points that lie on a wall there, less the share of beams that would have
gone through a wall. A place is sure if the score is high and no other place comes close: rooms that look alike from
where the robot stands give no answer, driving a little helps.
"""
import math
from dataclasses import dataclass

import cv2
import numpy as np

OCCUPIED = 50
NEAR = 0.10              # m: a lidar point this near a wall is on it
STEP, TURN = 0.15, 4.0   # m and degrees of the first, coarse search
KEPT = 60                # best coarse places that are looked at closely
APART = 0.5, math.radians(25)      # nearer than this (both) is the same place
SURE_SCORE = 0.7
SURE_LEAD = 0.10         # over the best other place
FEWEST_POINTS = 40
# "Find the robot", asked for by hand: finer and with more places looked at closely. It takes a place that fits less
# well, as furniture is moved and walls get lost, but still only one that stands out
THOROUGH = dict(step=0.10, turn=3.0, kept=200, sure_score=0.6, sure_lead=0.07)


@dataclass
class Found:
    pose: tuple          # (x, y, yaw) in the map
    score: float
    second: float        # score of the best other place
    sure_score: float = SURE_SCORE
    sure_lead: float = SURE_LEAD

    @property
    def sure(self):
        return self.score >= self.sure_score and self.score - self.second >= self.sure_lead


class Walls:
    def __init__(self, grid, resolution, origin):
        self.resolution, self.origin = resolution, np.asarray(origin, float)
        self.grid = np.asarray(grid)
        free = (self.grid < OCCUPIED).astype(np.uint8)
        self.distance = cv2.distanceTransform(free, cv2.DIST_L2, 5) * resolution      # m to the nearest wall

    def at(self, points, outside):
        """Distance to the nearest wall at the points (..., 2), `outside` of the map."""
        i = np.floor((points - self.origin) / self.resolution).astype(int)
        h, w = self.distance.shape
        inside = (i[..., 0] >= 0) & (i[..., 0] < w) & (i[..., 1] >= 0) & (i[..., 1] < h)
        out = np.full(inside.shape, outside, np.float32)
        out[inside] = self.distance[i[..., 1][inside], i[..., 0][inside]]
        return out

    def places(self, step):
        """(n, 2) free places, about `step` apart."""
        every = max(1, int(round(step / self.resolution)))
        rows, columns = np.nonzero(self.grid[::every, ::every] == 0)
        return self.origin + (np.stack([columns, rows], 1) * every + 0.5) * self.resolution


def rotated(points, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return points @ np.array([[c, s], [-s, c]])


def scores(walls, points, places, yaw, soft):
    """Score of each place (n, 2) with the robot turned to `yaw`. soft: m, how far from a wall still counts partly."""
    seen = places[:, None, :] + rotated(points, yaw)[None]
    on = np.exp(-(walls.at(seen, 9.0) / soft) ** 2).mean(1)
    # half way to what was seen there is nothing: a wall there speaks against the place
    between = places[:, None, :] + rotated(points * np.array([0.5, 0.5]), yaw)[None]
    through = (walls.at(between, 9.0) < walls.resolution * 0.5).mean(1)
    return on - through


def locate(grid, resolution, origin, points, thorough=False):
    """The best place, or None if there is too little to compare. thorough: see THOROUGH."""
    how = THOROUGH if thorough else dict(step=STEP, turn=TURN, kept=KEPT, sure_score=SURE_SCORE, sure_lead=SURE_LEAD)
    step, turn_step, kept = how['step'], how['turn'], how['kept']
    points = np.asarray(points, float).reshape(-1, 2)
    walls = Walls(grid, resolution, origin)
    places = walls.places(step)
    if len(points) < FEWEST_POINTS or not len(places):
        return None
    few = points[::max(1, len(points) // 60)]
    best = []                                     # (score, x, y, yaw)
    for yaw in np.radians(np.arange(0.0, 360.0, turn_step)):
        score = np.concatenate([scores(walls, few, places[i:i + 2000], yaw, 0.15) for i in range(0, len(places), 2000)])
        for k in np.argsort(score)[-kept:]:
            best.append((float(score[k]), places[k, 0], places[k, 1], yaw))
    best.sort(reverse=True)
    coarse = []
    for candidate in best:
        if not any(same(candidate[1:], other[1:]) for other in coarse):
            coarse.append(candidate)
        if len(coarse) == kept // 4:
            break

    shifts = np.arange(-step / 2, step / 2 + 1e-9, resolution / 2)
    around = np.array([(a, b) for a in shifts for b in shifts])
    close = []
    for _, x, y, yaw in coarse:
        tried = []
        for turn in yaw + np.radians(np.arange(-turn_step / 2, turn_step / 2 + 0.1, 1.0)):
            score = scores(walls, points, around + (x, y), turn, NEAR)
            k = score.argmax()
            tried.append((float(score[k]), x + around[k, 0], y + around[k, 1], float(turn)))
        close.append(max(tried))
    close.sort(reverse=True)
    score, x, y, yaw = close[0]
    others = [s for s, *pose in close[1:] if not same(pose, (x, y, yaw))]
    return Found((float(x), float(y), math.remainder(yaw, math.tau)), score, max(others, default=0.0),
                 how['sure_score'], how['sure_lead'])


def same(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1]) < APART[0] and abs(math.remainder(a[2] - b[2], math.tau)) < APART[1]
