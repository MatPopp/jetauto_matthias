"""The 3D view of the navigation page: the robot at its place, with the arm as it was commanded.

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

IN_MAP = 'Place of the robot in the map.'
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

    def __init__(self, model, width=700, height=640, shown=lambda: True):
        self.model, self.shown = model, shown        # shown: False while the view is in a tab behind another one
        self.view = WorldView(width=width, view_height=height)
        self.follow = pn.widgets.Toggle(name='Follow the robot', value=True, width=150)
        self.follow.link(self.view, value='follow')
        self.above = pn.widgets.Button(name='View from above', width=150)
        self.behind = pn.widgets.Button(name='View from behind', width=150)
        self.above.on_click(lambda event: self.view.show_from('above'))
        self.behind.on_click(lambda event: self.view.show_from('behind'))
        self.text = pn.pane.Str('', width=width, styles={'font-family': 'monospace', 'white-space': 'pre-wrap'})
        self.col = pn.Column(self.view, pn.Row(self.above, self.behind, self.follow), self.text)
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
        frame, poses = self.model.poses()
        self.view.set_poses(poses.round(4))              # rounded: noise is no change
        self.text.object = NO_ROBOT if not len(poses) or np.isnan(poses[0, 0]) else IN_MAP if frame == MAP else IN_ODOM
