"""The 3D view of the navigation page: the robot at its place, with the arm as it was commanded, in the 3D map.

All poses come from tf. robot_state_publisher calculates them from the servo positions that were *sent*: the model shows
neither that the arm is still on its way nor that it sags.
"""
import threading
import time

import numpy as np
import panel as pn

from jetauto_panel.navigation.map_source import MAP
from jetauto_panel.panels.world_view.world_view import WorldView
from jetauto_panel.robot import robot_model

URL = 'robot_model'            # the web server delivers robot_model.FOLDER there

IMAGE, HEIGHT, OFF = 'image', 'height', 'off'

IN_MAP = 'Place of the robot in the map.'
NO_CLOUD = 'No 3D points: only the 3D mapping makes them, the first ones after some seconds.'
ENDED = 'The mapping has ended. This is its last map, the place of the robot in it is not known any more.\n' \
        'Switch off "3D points" and "2D map on the floor" to see the robot again.'
IN_ODOM = 'No mapping program runs: place of the robot since it was switched on.'
NO_ROBOT = 'The position of the robot is not known (is the robot stack running?)'


class RobotModel:
    """The model and the poses of its parts, one for all pages. Making the model takes some seconds the first time."""
    KEEP = 0.08                # s, several pages share the poses

    def __init__(self, source, prepare=robot_model.prepare):
        self.source, self.prepare = source, prepare
        self.links, self.parts = [], []
        self.text = 'Preparing the model of the robot ...'
        self.lock = threading.Lock()
        self._poses, self._time = None, 0.0
        self.thread = threading.Thread(target=self.load, daemon=True)
        self.thread.start()

    def load(self):
        try:
            index = self.prepare()
            self.links = [p['link'] for p in index['parts']]
            self.parts = [dict(name=p['link'], url=f'{URL}/{p["file"]}?v={index["version"]}', color=p['color'])
                          for p in index['parts']]
            self.text = ''
        except Exception as e:
            self.text = f'No model of the robot: {e}'

    def poses(self):
        """(frame, n x 7 poses of the parts: position and quaternion, NaN where unknown)"""
        with self.lock:
            if self._poses is None or time.monotonic() - self._time > self.KEEP or len(self._poses[1]) != len(self.links):
                frame = self.source.frame()
                found = [self.source.lookup(frame, link) for link in self.links]
                values = [np.full(7, np.nan) if m is None else np.concatenate([m[:3, 3], quaternion(m)]) for m in found]
                self._poses, self._time = (frame, np.array(values).reshape(-1, 7)), time.monotonic()
            return self._poses


def quaternion(m):
    """x, y, z, w of the rotation in a 4 x 4 matrix."""
    r = m[:3, :3]
    # The largest eigenvector of this matrix is the quaternion, for every rotation (no special cases)
    k = np.array([[r[0, 0] - r[1, 1] - r[2, 2], 0, 0, 0],
                  [r[1, 0] + r[0, 1], r[1, 1] - r[0, 0] - r[2, 2], 0, 0],
                  [r[2, 0] + r[0, 2], r[2, 1] + r[1, 2], r[2, 2] - r[0, 0] - r[1, 1], 0],
                  [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], r[0, 0] + r[1, 1] + r[2, 2]]])
    q = np.linalg.eigh(k)[1][:, 3]
    return -q if q[3] < 0 else q


class WorldWidget:
    """One per browser page."""
    PERIOD_MS = 100
    MAP_EVERY = 20             # new points and a new map at most every 20th time (2 s): about 1 MB

    def __init__(self, model, width=700, height=640, shown=lambda: True, preview=False):
        """preview: only the view, small, without buttons, and less often up to date."""
        if preview:
            self.PERIOD_MS = 500             # the points and the map every 10 s
        self.source = model.source
        self.model, self.shown = model, shown        # shown: False while the view is in a tab behind another one
        self.view = WorldView(width=width, view_height=height)
        self.follow = pn.widgets.Toggle(name='Follow the robot', value=True, width=150)
        self.follow.link(self.view, value='follow')
        self.above = pn.widgets.Button(name='View from above', width=150)
        self.behind = pn.widgets.Button(name='View from behind', width=150)
        self.above.on_click(lambda event: self.view.show_from('above'))
        self.behind.on_click(lambda event: self.view.show_from('behind'))
        self.colors = pn.widgets.RadioButtonGroup(value=IMAGE, options={
            '3D points: colors of the camera': IMAGE, 'by height (blue = floor, red = 2 m)': HEIGHT, 'off': OFF})
        self.colors.link(self.view, value='cloud_colors')
        self.lidar = pn.widgets.Toggle(name='Lidar points', width=150)
        self.floor = pn.widgets.Toggle(name='2D map on the floor', width=150)
        self.floor.param.watch(lambda event: self.show_floor(), 'value')
        self.turn, self.shown_cloud, self.shown_floor, self.points = 0, 0, 0, None
        self.text = pn.pane.Str('', width=width, styles={'font-family': 'monospace', 'white-space': 'pre-wrap'})
        self.col = pn.Column(self.view, pn.Row(self.above, self.behind, self.follow),
                             self.colors, pn.Row(self.lidar, self.floor), self.text)
        if preview:
            self.col = pn.Column(self.view)
        self.update()

    def panel(self):
        return self.col

    def start(self):
        """Keeps the page up to date until it is closed."""
        pn.state.add_periodic_callback(self.update, self.PERIOD_MS)
        return self

    def update(self):
        if not self.shown():
            return
        if self.model.text:
            self.text.object = self.model.text
            return
        if self.view.parts != self.model.parts:
            self.view.parts = self.model.parts
        if self.turn % self.MAP_EVERY == 0 or self.points is None:
            self.show_cloud()
            self.show_floor()
        self.turn += 1

        frame, poses = self.model.poses()
        old_map = self.view.floor or (self.points is not None and self.colors.value != OFF)
        ended = frame != MAP and bool(old_map)
        if ended:                                        # odom and the last map do not fit together: show only the map
            poses = np.full_like(poses, np.nan)
        self.view.set_poses(poses.round(4))              # rounded: noise is no change
        scan = self.source.scan_in(frame, flat=False) if self.lidar.value and not ended else None
        self.view.set_scan(() if scan is None else scan.round(3))
        self.text.object = ENDED if ended else self.status(frame, poses)

    def status(self, frame, poses):
        if not len(poses) or np.isnan(poses[0, 0]):
            return NO_ROBOT
        if frame != MAP:
            return IN_ODOM
        if self.points is None:
            return f'{IN_MAP}\n{NO_CLOUD}'
        n, received = len(self.points.points), self.points.received
        return f'{IN_MAP}\n{n:,} 3D points' + (f' (of {received:,}, thinned)' if n < received else '')

    def show_cloud(self):
        number, cloud = self.source.cloud()
        if number != self.shown_cloud:
            self.shown_cloud, self.points = number, cloud
            self.view.set_cloud(*(() if cloud is None else (cloud.points, cloud.colors)))

    def show_floor(self):
        number, image = self.source.map_image() if self.floor.value else (0, None)
        if number != self.shown_floor:
            self.shown_floor = number
            self.view.set_floor(*(() if image is None else (image.cells, image.x, image.y, image.width, image.height)))
