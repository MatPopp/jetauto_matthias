#!/usr/bin/env python3
# encoding: utf-8
"""Takes out of the map what the lidar looks through. A small process of its own:
`python -m jetauto_panel.navigation.map_cleaner`.

    /map (slam_toolbox) + /scan + tf -> /map_nav, for the panel (which also saves it)
    the same + /nav/things           -> /map_drive, for Nav2: with things that are too low for the lidar

slam_toolbox counts how often a cell was ever occupied: what stood somewhere for a minute stays for minutes after it
was taken away. Here a cell is free as soon as the lidar has looked through it a few times in a row, and occupied again
(if the map says so) as soon as something is seen there. The cells under the robot are free, too: else one leftover
there keeps Nav2 from planning at all. Where the lidar does not look (behind, or too far) nothing changes.

Only for maps made from the lidar alone: with --keep the map is passed on as it is (3D mapping, its map also has what the
camera saw below the lidar).
"""
import json
import math
import sys
from collections import deque

import cv2
import numpy as np

from jetauto_panel.drive import approach as ap

SIZE = 1200                # cells each way of what is remembered, around the origin of the map (60 m at 5 cm)
NEEDED = 3                 # scans in a row looking through a cell until it is free (at PERIOD: 0.6 s)
PERIOD = 0.2               # s
SHORT = 0.10               # m: the last part of a beam clears nothing, the place of the robot is not that exact
FARTHEST = 4.0             # m: farther nothing is cleared, a small error of the direction is large there
NEAREST = 0.12             # m
OCCUPIED = 50
THINGS = 'nav/things'      # String: JSON list of outlines [[x, y], ...] in the map, m


def paint(grid, resolution, origin, outlines):
    """A copy of the occupancy grid (height, width) in which the outlines are occupied, too."""
    grid = np.array(grid, np.int8)
    if len(outlines):
        painted = np.zeros(grid.shape, np.uint8)
        for outline in outlines:
            cells = np.floor((np.asarray(outline, float) - np.asarray(origin)) / resolution).astype(np.int32)
            cv2.fillPoly(painted, [cells.reshape(-1, 1, 2)], 1)
        grid[painted > 0] = 100
    return grid


class MapCleaner:
    """What the lidar has looked through. No ROS; places are in the map, in m."""

    def __init__(self, resolution):
        self.resolution = resolution
        self.through = np.zeros((SIZE, SIZE), np.uint8)

    def cells(self, points):
        """(rows, columns) of points (n, 2), those outside of what is remembered left out."""
        i = np.floor(points / self.resolution).astype(int) + SIZE // 2
        i = i[((i >= 0) & (i < SIZE)).all(1)]
        return i[:, 1], i[:, 0]

    def scan(self, origin, angles, ranges):
        """One scan. origin: (x, y) of the lidar, angles: of the beams in the map, rad."""
        good = np.isfinite(ranges) & (ranges >= NEAREST)
        angles, ranges = angles[good], ranges[good]
        direction = np.stack([np.cos(angles), np.sin(angles)], 1)
        steps = np.arange(NEAREST, FARTHEST, self.resolution / 2)
        free = steps[None, :] < ranges[:, None] - SHORT
        passed = np.zeros((SIZE, SIZE), bool)
        passed[self.cells((origin + direction[:, None, :] * steps[None, :, None])[free])] = True
        # what is hit, and the cells around it: a wall seen at a flat angle is also passed by the next beams
        hits = origin + direction * ranges[:, None]
        around = np.array([(a, b) for a in (-1, 0, 1) for b in (-1, 0, 1)]) * self.resolution
        hit = self.cells((hits[:, None, :] + around[None]).reshape(-1, 2))
        self.through[passed] = np.minimum(self.through[passed] + 1, NEEDED)
        self.through[hit] = 0

    def robot(self, x, y, yaw):
        """The robot stands there, so nothing else does."""
        f, b, h = ap.FOOTPRINT['front'], ap.FOOTPRINT['back'], ap.FOOTPRINT['half_width']
        u, v = np.meshgrid(np.arange(-b, f, self.resolution / 2), np.arange(-h, h, self.resolution / 2))
        c, s = math.cos(yaw), math.sin(yaw)
        inside = np.stack([x + c * u - s * v, y + s * u + c * v], -1).reshape(-1, 2)
        self.through[self.cells(inside)] = NEEDED

    def clean(self, grid, origin):
        """grid: (height, width) of the map as an occupancy grid with its lower left corner at origin. Returns a copy."""
        rows, columns = np.nonzero(grid >= OCCUPIED)
        middle = np.stack([columns, rows], 1) * self.resolution + np.asarray(origin) + self.resolution / 2
        i = np.clip(np.floor(middle / self.resolution).astype(int) + SIZE // 2, 0, SIZE - 1)
        gone = self.through[i[:, 1], i[:, 0]] >= NEEDED
        cleaned = grid.copy()
        cleaned[rows[gone], columns[gone]] = 0
        return cleaned


def newest_placed(scans, place):
    """Takes the newest scan of which place(scan) is known out of `scans` (oldest first), with all older ones.
    Returns (scan, place), or None and leaves them: the place of the newest often arrives only after it."""
    for number, scan in enumerate(reversed(scans)):
        where = place(scan)
        if where is not None:
            for _ in range(len(scans) - number):
                scans.popleft()
            return scan, where
    return None


def main():
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from tf2_ros import Buffer, TransformException, TransformListener

    keep = '--keep' in sys.argv[1:]
    rclpy.init()
    node = Node('map_cleaner')
    buffer = Buffer()
    TransformListener(buffer, node, spin_thread=False)
    kept = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    out = node.create_publisher(OccupancyGrid, 'map_nav', kept)
    to_drive = node.create_publisher(OccupancyGrid, 'map_drive', kept)
    state = dict(map=None, new=False, cleaner=None, sent=None, things=[], new_things=False)
    scans = deque(maxlen=3)          # not looked at yet

    def on_map(msg):
        state.update(map=msg, new=True)

    def on_things(msg):
        state.update(things=json.loads(msg.data), new_things=True)

    def publish(msg, grid):
        """grid: None if it is the same as before."""
        origin = msg.info.origin.position.x, msg.info.origin.position.y
        if grid is not None:
            state['grid'] = grid
            out.publish(copy_of(msg, grid))
        if grid is not None or state['new_things']:
            state['new_things'] = False
            to_drive.publish(copy_of(msg, paint(state['grid'], msg.info.resolution, origin, state['things'])))

    def copy_of(msg, grid):
        copy = OccupancyGrid(header=msg.header, info=msg.info)
        copy.data.frombytes(grid.tobytes())
        return copy

    def place(frame, stamp):
        t = buffer.lookup_transform('map', frame, stamp).transform
        return t.translation.x, t.translation.y, 2 * math.atan2(t.rotation.z, t.rotation.w)

    def scan_place(scan):
        try:
            return place(scan.header.frame_id, Time.from_msg(scan.header.stamp))
        except TransformException:
            return None

    def look():
        cleaner = state['cleaner']
        try:
            cleaner.robot(*place('base_footprint', Time()))
        except TransformException:
            pass
        found = newest_placed(scans, scan_place)
        if found is None:
            return
        scan, (x, y, yaw) = found
        ranges = np.array(scan.ranges, float)
        angles = yaw + scan.angle_min + scan.angle_increment * np.arange(len(ranges))
        cleaner.scan(np.array([x, y]), angles, ranges)

    def tick():
        msg = state['map']
        if msg is None:
            return
        info, new = msg.info, state['new']
        grid = np.array(msg.data, np.int8).reshape(info.height, info.width)
        if keep:
            state['new'] = False
            publish(msg, grid if new else None)
            return
        if state['cleaner'] is None or state['cleaner'].resolution != info.resolution:
            state['cleaner'] = MapCleaner(info.resolution)
        look()
        cleaned = state['cleaner'].clean(grid, (info.origin.position.x, info.origin.position.y))
        data = cleaned.tobytes()
        changed = new or data != state['sent']
        state.update(new=False, sent=data)
        publish(msg, cleaned if changed else None)

    node.create_subscription(OccupancyGrid, 'map', on_map, kept)
    node.create_subscription(String, THINGS, on_things, kept)
    if not keep:
        node.create_subscription(LaserScan, 'scan', scans.append, qos_profile_sensor_data)
    node.create_timer(PERIOD, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
