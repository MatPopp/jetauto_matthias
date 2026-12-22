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


@dataclass
class Cloud:
    points: np.ndarray         # n x 3, float32
    colors: np.ndarray         # n x 3, uint8: red, green, blue
    received: int              # points before thinning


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


def scan_points_3d(msg, pose):
    """The points of a scan (n x 3) at the height of the lidar, `pose` is that of the lidar."""
    flat = scan_points(msg)
    return flat @ pose[:3, :2].T + pose[:3, 3]


def cloud(msg, most=150000):
    """Cloud of a sensor_msgs/PointCloud2 with x, y, z and maybe rgb, thinned to at most `most` points."""
    at = {f.name: f.offset for f in msg.fields}
    end = '>' if msg.is_bigendian else '<'
    names = ['x', 'y', 'z'] + [n for n in ('rgb', 'rgba') if n in at][:1]
    kind = np.dtype({'names': names, 'formats': [end + 'f4'] * 3 + [end + 'u4'] * (len(names) - 3),
                     'offsets': [at[n] for n in names], 'itemsize': msg.point_step})
    rows = np.ndarray((msg.height, msg.width), kind, bytes(msg.data), strides=(msg.row_step, msg.point_step)).ravel()
    points = np.stack([rows['x'], rows['y'], rows['z']], axis=1).astype(np.float32)
    ok = np.isfinite(points).all(axis=1)
    if len(names) > 3:
        packed = rows[names[3]]
        colors = np.stack([packed >> 16 & 255, packed >> 8 & 255, packed & 255], axis=1).astype(np.uint8)
    else:
        colors = np.full((len(points), 3), 200, np.uint8)
    points, colors = points[ok], colors[ok]
    keep = thin(points, most)
    return Cloud(points[keep], colors[keep], len(points))


def thin(points, most, cell=0.06):
    """Indices of at most `most` points: one per cell of a grid that is made coarser until they are few enough."""
    keep = np.arange(len(points))
    if len(points) <= most:
        return keep
    low = points.min(axis=0)
    while len(keep) > most:
        i = ((points - low) / cell).astype(np.int64)
        keep = np.sort(np.unique((i[:, 0] << 42) + (i[:, 1] << 21) + i[:, 2], return_index=True)[1])
        cell *= 1.25
    return keep
