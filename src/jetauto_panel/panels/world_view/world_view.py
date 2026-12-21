"""3D view of a robot with three.js as a Panel component. Knows nothing about ROS.

    python -m jetauto_panel.panels.world_view.world_view        # demo: a box that drives in a circle, with a moving arm

Mouse: left = turn, right = move, wheel = zoom. Touch: one finger = turn, two = move and zoom.

The JavaScript is in js/src. After a change: cd js && npm ci && npm run build. The result (js/dist) is in git and
contains three.js, so the robot needs neither Node nor internet.
"""
from pathlib import Path

import numpy as np
import panel as pn
import param
from panel.custom import JSComponent

pn.extension()


class WorldView(JSComponent):
    parts = param.List(default=[], doc="The meshes: [{'name', 'url' of an STL file, 'color' '#rrggbb'}], the body first")
    poses = param.Bytes(default=b'', doc='set_poses()')
    follow = param.Boolean(default=True, doc='The camera moves along with the robot')
    view = param.String(default='', doc='show_from()')
    view_height = param.Integer(default=600, constant=True, doc='Pixels')

    _esm = Path(__file__).parent / 'js' / 'dist' / 'world_view.mjs'

    def __init__(self, **params):
        super().__init__(**params)
        self._views = 0

    def set_poses(self, poses):
        """n x 7: x, y, z in m and the quaternion x, y, z, w of each part. A part with NaN is not shown."""
        data = np.asarray(poses, '<f4').reshape(-1, 7).tobytes()
        if data != self.poses:
            self.poses = data

    def show_from(self, where):
        """Puts the camera 'above' or 'behind' the robot."""
        self._views += 1
        self.view = f'{where} {self._views}'          # the number: the same view again is a change, too


def demo():
    import math
    import tempfile
    import time

    def box(path, low, high):
        c = np.array([[(low, high)[(i >> k) & 1][k] for k in range(3)] for i in range(8)])
        quads = ((0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5))
        t = np.zeros(12, np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
        t['v'] = [c[list(f)].ravel() for a, b, d, e in quads for f in ((a, b, d), (a, d, e))]
        path.write_bytes(bytes(80) + np.uint32(12).tobytes() + t.tobytes())

    folder = Path(tempfile.mkdtemp(prefix='world_view_demo_'))
    box(folder / 'body.stl', (-0.14, -0.1, 0.02), (0.14, 0.1, 0.15))
    box(folder / 'arm.stl', (-0.015, -0.015, 0), (0.015, 0.015, 0.3))
    started = time.monotonic()

    def page():
        w = WorldView(parts=[dict(name='body', url='demo/body.stl', color='#cad1ee'),
                             dict(name='arm', url='demo/arm.stl', color='#e08030')], width=800)

        def move():
            a = (time.monotonic() - started) * 0.3
            yaw, tilt = a + math.pi / 2, 0.8 * math.sin(3 * a)
            s, c, st, ct = math.sin(yaw / 2), math.cos(yaw / 2), math.sin(tilt / 2), math.cos(tilt / 2)
            w.set_poses([(math.cos(a), math.sin(a), 0, 0, 0, s, c),
                         (math.cos(a), math.sin(a), 0.15, -s * st, c * st, s * ct, c * ct)])
        pn.state.add_periodic_callback(move, 100)
        return w

    pn.serve(page, port=22223, static_dirs={'demo': str(folder)}, allow_websocket_origin=['*'], show=False)


if __name__ == '__main__':
    demo()
