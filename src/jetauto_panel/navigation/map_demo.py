"""Demo of the 2D map without robot: a made-up room, a robot that drives in a circle and a simulated lidar.

    python -m jetauto_panel.navigation.map_demo          # port 22225

The page shows the real MapWidget and MapEditor. The map appears where the lidar has looked, as during a mapping. The
robot drives in a circle until "Move to pose" or "Stop". What is drawn is kept in ~/.cache/jetauto_map_demo. A few containers and
objects arrive as from a detector.
Nothing is read from or sent to the robot. ROS must be installed, because the widget's modules import it, but nothing of it has to run.
"""
import math
import threading
import time
from pathlib import Path

import numpy as np
import panel as pn

from jetauto_panel.navigation import conversions as conv
from jetauto_panel.navigation.annotations import AnnotationStore
from jetauto_panel.navigation.map_editor import MapEditor
from jetauto_panel.navigation.map_files import Refused
from jetauto_panel.navigation.map_source import MAP
from jetauto_panel.navigation.map_widget import MapWidget

RES = 0.05                                     # m per cell
X, Y, WIDTH, HEIGHT = -3.0, -2.5, 6.0, 5.0     # the room, m
# Furniture: (x, y, width, height), the robot's circle goes between them
BOXES = [(-0.3, -0.25, 0.6, 0.5), (1.9, 1.3, 0.7, 0.5), (-2.95, -0.6, 0.45, 1.6), (0.9, -2.45, 1.2, 0.35),
         (-1.9, 1.6, 0.25, 0.25)]
RADIUS, SPEED = 1.3, 0.25                      # of the circle, m and m/s
TURN = 1.0                                     # rad/s
CLEARANCE = 0.18                               # m from the middle of the robot to a wall
# What a detector could send, made up
DETECTIONS = [dict(id=1, kind='container', x=-2.1, y=-1.8, label='box'), dict(id=2, kind='container', x=2.4, y=-0.4),
              dict(id=3, kind='object', x=0.6, y=1.75, label='sock'), dict(id=4, kind='object', x=-1.0, y=-0.85),
              dict(id=5, kind='object', x=2.0, y=-1.7)]
RAYS, RANGE = 360, 3.0                         # lidar; short, so that the map is not complete at once


def room():
    """The true room: True where a cell is occupied, first row = smallest y."""
    wall = np.zeros((round(HEIGHT / RES), round(WIDTH / RES)), bool)
    wall[[0, -1], :] = wall[:, [0, -1]] = True
    for x, y, w, h in BOXES:
        col, row = round((x - X) / RES), round((y - Y) / RES)
        wall[row:row + round(h / RES), col:col + round(w / RES)] = True
    return wall


class DemoSource:
    """Stands in for MapSource (the four methods that MapWidget uses), and for driving: goto() and stop()."""
    STEP = 0.1                                 # s, the simulation is at most this often calculated

    def __init__(self, clock=time.monotonic):
        self.clock, self.start = clock, clock()
        self.lock = threading.Lock()
        self.wall = room()
        self.cells = np.full(self.wall.shape, conv.UNKNOWN, np.uint8)
        self.number, self.time = 0, None
        self.pose, self.points = np.eye(4), np.empty((0, 2))
        self.at = (RADIUS, 0.0, math.pi / 2)   # x, y, yaw of the robot
        self.way = None                        # None: the circle, else [(seconds, from, to), ...]
        self.way_start = 0.0

    def step(self):
        """Moves the robot to where it is now, scans and adds what was seen to the map."""
        with self.lock:
            now = self.clock()
            if self.time is not None and now - self.time < self.STEP:
                return
            self.time = now
            x, y, yaw = self.at = self.place(now)
            pose = np.eye(4)
            pose[:2, :2] = [[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]
            pose[:2, 3] = x, y
            self.pose = pose
            self.scan(x, y, yaw)
            self.number += 1

    def place(self, now):
        """x, y, yaw of the robot at the time `now`."""
        if self.way is None:
            angle = (now - self.start) * SPEED / RADIUS
            return RADIUS * math.cos(angle), RADIUS * math.sin(angle), angle + math.pi / 2
        t = now - self.way_start
        for seconds, a, b in self.way:
            if t < seconds:
                part = t / seconds
                turn = math.remainder(b[2] - a[2], 2 * math.pi)
                return a[0] + part * (b[0] - a[0]), a[1] + part * (b[1] - a[1]), a[2] + part * turn
            t -= seconds
        return self.way[-1][2] if self.way else self.at

    def goto(self, target):
        """Turns, drives straight to the pose and turns to its direction. No way around things."""
        with self.lock:
            x, y, yaw = self.place(self.clock())
            distance = math.hypot(target.x - x, target.y - y)
            if not self.free(x, y, target.x, target.y):
                raise Refused(f'Cannot drive to {target.name}: something is in the straight way')
            heading = math.atan2(target.y - y, target.x - x) if distance > 0.02 else target.yaw
            legs = [((x, y, yaw), (x, y, heading)), ((x, y, heading), (target.x, target.y, heading)),
                    ((target.x, target.y, heading), (target.x, target.y, target.yaw))]
            self.way = [(max(abs(math.remainder(b[2] - a[2], 2 * math.pi)) / TURN,
                             math.hypot(b[0] - a[0], b[1] - a[1]) / SPEED, 0.001), a, b) for a, b in legs]
            self.way_start = self.clock()

    def stop(self):
        with self.lock:
            here = self.place(self.clock())
            self.way, self.way_start = [(0.001, here, here)], self.clock()

    def free(self, x0, y0, x1, y1):
        """True if the robot can drive the straight line."""
        n = int(math.hypot(x1 - x0, y1 - y0) / RES) + 2
        around = np.linspace(0, 2 * math.pi, 24, endpoint=False)
        px = np.linspace(x0, x1, n)[:, None] + CLEARANCE * np.cos(around)
        py = np.linspace(y0, y1, n)[:, None] + CLEARANCE * np.sin(around)
        col, row = np.floor((px - X) / RES).astype(int), np.floor((py - Y) / RES).astype(int)
        if col.min() < 0 or row.min() < 0 or col.max() >= self.wall.shape[1] or row.max() >= self.wall.shape[0]:
            return False
        return not self.wall[row, col].any()

    def scan(self, x, y, yaw):
        angles = yaw + np.linspace(0, 2 * np.pi, RAYS, endpoint=False)
        r = np.arange(0.0, RANGE, RES / 2)
        px, py = x + np.outer(np.cos(angles), r), y + np.outer(np.sin(angles), r)      # rays x distances
        col = np.clip(((px - X) / RES).astype(int), 0, self.wall.shape[1] - 1)
        row = np.clip(((py - Y) / RES).astype(int), 0, self.wall.shape[0] - 1)
        hit = self.wall[row, col]
        before = np.cumsum(hit, axis=1) == 0   # the ray has not reached anything yet
        self.cells[row[before], col[before]] = 0
        ray = np.flatnonzero(hit.any(axis=1))
        first = hit[ray].argmax(axis=1)
        self.cells[row[ray, first], col[ray, first]] = 100
        self.points = np.stack([px[ray, first], py[ray, first]], axis=1)

    def map_image(self):
        self.step()
        return self.number, conv.MapImage(self.cells.copy(), X, Y, WIDTH, HEIGHT)

    def frame(self):
        return MAP

    def robot(self, frame):
        self.step()
        return self.pose

    def scan_in(self, frame):
        self.step()
        return self.points


def page(source, store):
    widget = MapWidget(source).start()
    # sent again and again, as a detector does: what was deleted stays deleted
    pn.state.add_periodic_callback(lambda: store.set_detections('demo', DETECTIONS), 2000)
    return MapEditor(widget, store, move=source.goto, stop=source.stop).start().panel()


def main():
    source = DemoSource()                      # one for all browsers: they see the same robot and the same arrows
    store = AnnotationStore(Path.home() / '.cache/jetauto_map_demo')
    store.set_detections('demo', DETECTIONS)
    pn.serve(lambda: page(source, store), port=22225, show=False, allow_websocket_origin=['*'])


if __name__ == '__main__':
    main()
