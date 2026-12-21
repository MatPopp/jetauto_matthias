#!/usr/bin/env python3
# encoding: utf-8
"""Smooth motion of the arm along a path in servo space: limited acceleration and jerk, soft landing.

The servos are not asked to start and stop within every command (like "go there in 0.1 s" one after the other did,
which brakes the shoulder servo hard at the end of a move). Instead the speed along the path rises and falls smoothly,
and the last steps are driven slowly. No ROS, no hardware: `profile()` only calculates the points.

    points = profile([start, above, grip], Limits(300, 900, 6000))    # one motion, no stop above
    for p in points: send(p.q, ...); wait(p.dt)
"""
import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Limits:
    v_max: float = 300.0       # servo steps per second along the path (the servo that moves most)
    a_max: float = 900.0       # steps per second²
    j_max: float = 6000.0      # steps per second³
    v_land: float = 80.0       # speed where the soft landing starts
    land: float = 20.0         # steps before the end that are driven slowly
    blend: float = 12.0        # steps: corners of the path are rounded within this distance


@dataclass(frozen=True)
class Point:
    t: float                   # s since the start
    q: np.ndarray
    s: float                   # steps travelled along the path
    v: float                   # steps per second


def _length(a, b):
    return float(np.abs(np.asarray(b, float) - np.asarray(a, float)).max())


def rounded_path(waypoints, blend, step=1.0):
    """The polyline through the waypoints with the corners cut by a small curve. Returns (points, cumulative steps)."""
    pts = [np.asarray(w, float) for w in waypoints]
    dense = [pts[0]]
    for i in range(1, len(pts)):
        a, b = pts[i - 1], pts[i]
        # the part of the segment that is not given to a corner at either end
        if i < len(pts) - 1:
            c = pts[i + 1]
            before = min(blend, _length(a, b) / 2)
            after = min(blend, _length(b, c) / 2)
            p0 = b + (a - b) * (before / max(_length(a, b), 1e-9))
            p2 = b + (c - b) * (after / max(_length(b, c), 1e-9))
            _line(dense, p0, step)
            n = max(2, int(math.ceil((before + after) / step)))
            for k in range(1, n + 1):
                u = k / n
                dense.append((1 - u) ** 2 * p0 + 2 * u * (1 - u) * b + u ** 2 * p2)
        else:
            _line(dense, b, step)
    cumulative = np.concatenate([[0.0], np.cumsum([_length(p, q) for p, q in zip(dense, dense[1:])])])
    return np.array(dense), cumulative


def _line(dense, goal, step):
    start = dense[-1]
    n = max(1, int(math.ceil(_length(start, goal) / step)))
    for k in range(1, n + 1):
        dense.append(start + (goal - start) * (k / n))


def profile(waypoints, limits=Limits(), period=0.05):
    """Points every `period` seconds from the first to the last waypoint, ending exactly there at rest."""
    dense, cumulative = rounded_path(waypoints, limits.blend)
    total = float(cumulative[-1])
    if total < 0.5:
        return [Point(0.0, dense[-1], total, 0.0)]
    lim = limits
    s = v = a = 0.0
    t = 0.0
    out = [Point(0.0, dense[0], 0.0, 0.0)]
    for _ in range(int(60 / period)):
        remaining = total - s
        if remaining <= max(0.3, v * period) and v <= lim.v_land:
            break
        # The speed the arm may have here: the cruise speed, braking in time (a_max/2 leaves room for the jerk limit),
        # slowly over the last steps
        braking = max(remaining - lim.land, 0.0)
        wanted = min(lim.v_max, math.sqrt(lim.v_land ** 2 + 2 * (lim.a_max / 2) * braking))
        if remaining < lim.land:
            wanted = max(15.0, lim.v_land * remaining / lim.land)
        # Acceleration follows what is needed, but changes only as fast as the jerk allows
        needed = np.clip((wanted - v) / (2 * period), -lim.a_max, lim.a_max)
        a += float(np.clip(needed - a, -lim.j_max * period, lim.j_max * period))
        v = max(0.0, v + a * period)
        s = min(total, s + v * period)
        t += period
        out.append(Point(t, _at(dense, cumulative, s), s, v))
    out.append(Point(t + period, dense[-1], total, 0.0))
    return out


def _at(dense, cumulative, s):
    i = int(np.clip(np.searchsorted(cumulative, s, side='right') - 1, 0, len(dense) - 2))
    span = cumulative[i + 1] - cumulative[i]
    u = 0.0 if span <= 0 else (s - cumulative[i]) / span
    return dense[i] + (dense[i + 1] - dense[i]) * u


def duration(points):
    return points[-1].t


def deviation(points, waypoints):
    """Largest distance (steps, max-norm) between the profile points and the polyline: how much corners are cut."""
    worst = 0.0
    way = [np.asarray(w, float) for w in waypoints]
    for p in points:
        best = min(_distance_to_segment(p.q, a, b) for a, b in zip(way, way[1:]))
        worst = max(worst, best)
    return worst


def _distance_to_segment(p, a, b):
    d = b - a
    u = 0.0 if not d.any() else float(np.clip(np.dot(p - a, d) / np.dot(d, d), 0, 1))
    return float(np.abs(p - (a + d * u)).max())
