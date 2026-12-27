#!/usr/bin/env python3
# encoding: utf-8
"""Where is the floor, and how high above it is every point of the depth image? (No ROS and no robot motion in here.)

    view = View(depth_mm, K, servo_pulses)         # raises NoFloor
    view.height[row, column]                       # mm above the floor, nan without a reading

The arm sags and the camera is not mounted exactly, so the floor is fitted in every image. Lengths in mm, frame
base_link (arm/geometry.py), but heights are measured from the fitted floor.
"""
import copy
import functools
import math

import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.grip.suggestion import depth_frame

FAR = 2000.0           # beyond this the depth image is too rough
LEVEL = 0.2            # the fitted floor may be tilted this much against the arm model (mm per mm)
OFFSET = 60.0          # ... and be this much higher or lower
TRIES = 150
ON_FLOOR = 7.0         # mm


@functools.lru_cache(maxsize=2)
def _rays(shape, k):
    v, u = np.mgrid[:shape[0], :shape[1]]
    return geo.unproject(u, v, 1.0, np.array(k).reshape(3, 3))


def _level(plane):
    """Rotation (3, 3) that turns the normal of the floor upwards."""
    normal = np.array([-plane[0], -plane[1], 1.0])
    x, y, z = normal / np.linalg.norm(normal)
    k = np.array([[0, 0, -x], [0, 0, -y], [x, y, 0]])
    return np.eye(3) + k + k @ k / (1 + z)


class NoFloor(Exception):
    pass


def fit_floor(points):
    """(a, b, c): the floor is at z = a x + b y + c. points: (n, 3), z from the floor of the arm model."""
    distance = np.hypot(points[:, 0], points[:, 1])
    points = points[(distance < FAR) & (np.abs(points[:, 2]) < OFFSET + LEVEL * distance)]
    if len(points) < 500:
        raise NoFloor('too few depth readings near the floor')
    a, z = np.c_[points[:, :2], np.ones(len(points))], points[:, 2]
    few = slice(None, None, max(1, len(points) // 3000))
    some = slice(None, None, max(1, len(points) // 8000))
    a_some, z_some = a[some], z[some]
    rng, best, plane = np.random.default_rng(0), 0, None
    for pick in rng.integers(0, len(points), (TRIES, 3)):
        try:
            p = np.linalg.solve(a[pick], z[pick])
        except np.linalg.LinAlgError:
            continue
        if max(abs(p[0]), abs(p[1])) > LEVEL or abs(p[2]) > OFFSET:
            continue
        count = np.count_nonzero(np.abs(a[few] @ p - z[few]) < ON_FLOOR)
        if count > best:
            best, plane = count, p
    if plane is None or best < 0.1 * len(a[few]):
        raise NoFloor('no floor in the depth image')
    for _ in range(3):
        near = np.abs(a_some @ plane - z_some) < ON_FLOOR
        plane = np.linalg.lstsq(a_some[near], z_some[near], rcond=None)[0]
    return plane


class View:
    """The depth image as points above the floor."""

    def __init__(self, depth, K, pulses):
        self.depth, self.K = depth, K
        self.valid = depth > 0
        self.frame = depth_frame(depth)                 # x0, y0, x1, y1 of the area with readings
        pose = geo.camera_pose(np.asarray(pulses, float))
        self.turn = pose[:3, :3]
        rays = _rays(depth.shape, tuple(np.ravel(K))) @ self.turn.T
        camera = pose[:3, 3] - [0, 0, geo.FLOOR_Z]
        plane = fit_floor((camera + rays * depth[..., None])[self.valid][::3])
        # The arm or the camera is tilted that much more than the servos say: turned until the floor is level.
        # Afterwards it is at the height plane[2] everywhere
        level = _level(plane)
        self.tilt = math.degrees(math.acos(level[2, 2]))
        self.turn = level @ self.turn
        rays = rays @ level.T
        away = plane[0] * camera[0] + plane[1] * camera[1] + plane[2]            # floor below the camera
        plane = np.array([0.0, 0.0, camera[2] - (camera[2] - away) * level[2, 2]])
        points = camera + rays * depth[..., None]
        self.plane = plane
        above = lambda p: p[..., 2] - plane[2]
        self.xy = points[..., :2]
        self.height = np.where(self.valid, above(points), np.nan)
        self.distance = np.where(self.valid, np.hypot(points[..., 0], points[..., 1]), np.nan)
        # A pixel sees the height h above the floor at camera + rays * (camera_height - h) / falls
        self.rays, self.camera, self.camera_height = rays, camera, float(above(camera))
        self.falls = self.camera_height - above(camera + rays)          # loss of height per mm of depth

    def seen_at_height(self, mask, height=0.0):
        """Where the pixels of the mask look through the plane this high above the floor: (n, 2), nan above it."""
        falls = self.falls[mask]
        t = np.where(falls > 1e-3, (self.camera_height - height) / np.where(falls > 1e-3, falls, 1), np.nan)
        return self.camera[:2] + self.rays[mask][:, :2] * t[:, None]

    def pixels_of(self, xy):
        """Where points (n, 2) on the floor are in the image: columns, rows, and their depth."""
        a, b, c = self.plane
        points = np.c_[xy, xy @ [a, b] + c] - self.camera
        x, y, z = (points @ self.turn).T
        z = np.where(z > 1, z, np.nan)
        columns, rows = self.K[0, 0] * x / z + self.K[0, 2], self.K[1, 1] * y / z + self.K[1, 2]
        behind = np.isnan(z)
        return np.where(behind, -1, columns).round().astype(int), np.where(behind, -1, rows).round().astype(int), z

    def window(self, rows, columns):
        """A part of the view (two slices), to measure one region without going through the whole image."""
        part = copy.copy(self)
        for name in ('depth', 'valid', 'xy', 'height', 'distance', 'rays', 'falls'):
            setattr(part, name, getattr(self, name)[rows, columns])
        return part
