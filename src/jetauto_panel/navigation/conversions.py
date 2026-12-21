"""From ROS messages to what the browser shows. Only calculation: no ROS node, no Panel.

Lengths in m, angles in rad. A pose is a 4 x 4 matrix.
"""
import math
from dataclasses import dataclass

import numpy as np

UNKNOWN = 101                  # value of a cell nobody has seen, 0 - 100: probability that it is occupied

# Outline of the robot around base_footprint, from the mesh of its body (x forward, y left)
FRONT, BACK, SIDE = 0.142, -0.143, 0.106
BODY = np.array([(FRONT, SIDE), (BACK, SIDE), (BACK, -SIDE), (FRONT, -SIDE)])
NOSE = np.array([(FRONT - 0.02, 0.0), (0.02, 0.07), (0.02, -0.07)])        # arrow that shows where the front is


@dataclass
class MapImage:
    cells: np.ndarray          # uint8, first row = smallest y: 0 - 100 or UNKNOWN
    x: float                   # lower left corner in the map frame
    y: float
    width: float
    height: float


def pose_matrix(translation, rotation):
    """4 x 4 matrix of a geometry_msgs translation and quaternion."""
    x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
    n = x * x + y * y + z * z + w * w
    s = 2.0 / n if n > 0 else 0.0
    m = np.eye(4)
    m[:3, :3] = [[1 - s * (y * y + z * z), s * (x * y - z * w), s * (x * z + y * w)],
                 [s * (x * y + z * w), 1 - s * (x * x + z * z), s * (y * z - x * w)],
                 [s * (x * z - y * w), s * (y * z + x * w), 1 - s * (x * x + y * y)]]
    m[:3, 3] = translation.x, translation.y, translation.z
    return m


def yaw_of(pose):
    return math.atan2(pose[1, 0], pose[0, 0])


def place(points, pose):
    """Points (n x 2, z = 0) of a frame, seen from above in the frame the pose refers to."""
    points = np.asarray(points, float).reshape(-1, 2)
    return points @ pose[:2, :2].T + pose[:2, 3]


def grid_image(msg):
    """MapImage of a nav_msgs/OccupancyGrid, None if it is empty."""
    info = msg.info
    if info.width == 0 or info.height == 0:
        return None
    cells = np.array(msg.data, dtype=np.int8).reshape(info.height, info.width)
    cells = np.where((cells < 0) | (cells > 100), UNKNOWN, cells).astype(np.uint8)
    res = info.resolution
    pose = pose_matrix(info.origin.position, info.origin.orientation)
    if abs(yaw_of(pose)) < 1e-4:
        return MapImage(cells, pose[0, 3], pose[1, 3], info.width * res, info.height * res)
    # The browser can only show upright images: a turned map is sampled again
    w, h = info.width * res, info.height * res
    corners = place([(0, 0), (w, 0), (0, h), (w, h)], pose)
    low, high = corners.min(axis=0), corners.max(axis=0)
    nx, ny = np.ceil((high - low) / res - 1e-6).astype(int)
    xs, ys = np.meshgrid(low[0] + (np.arange(nx) + 0.5) * res, low[1] + (np.arange(ny) + 0.5) * res)
    inside = (np.stack([xs.ravel(), ys.ravel()], axis=1) - pose[:2, 3]) @ pose[:2, :2]
    col, row = np.floor(inside / res).astype(int).T
    ok = (col >= 0) & (col < info.width) & (row >= 0) & (row < info.height)
    out = np.full(nx * ny, UNKNOWN, np.uint8)
    out[ok] = cells[row[ok], col[ok]]
    return MapImage(out.reshape(ny, nx), low[0], low[1], nx * res, ny * res)


def scan_points(msg):
    """Points (n x 2) of a sensor_msgs/LaserScan in the frame of the lidar, without missing and invalid ranges."""
    ranges = np.asarray(msg.ranges, float)
    angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment
    ok = np.isfinite(ranges) & (ranges >= max(msg.range_min, 1e-3)) & (ranges <= msg.range_max)
    return np.stack([np.cos(angles[ok]), np.sin(angles[ok])], axis=1) * ranges[ok, None]
