"""The 3D view: robot description, poses, widget. Nothing real is moved or read."""
import math
import os
import re
import shutil
import struct
import tempfile
import threading
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from jetauto_panel.panels.world_view.world_view import WorldView
from jetauto_panel.robot import robot_model as rm

try:
    from jetauto_panel.navigation import world_widget as ww
except ImportError:
    ww = None

URDF = '''<robot name="r">
  <material name="green"><color rgba="0 1 0 1"/></material>
  <link name="base"><visual><origin xyz="1 2 3" rpy="0 0 1.5707963"/>
    <geometry><mesh filename="package://rosorin_description/meshes/a/base.stl" scale="0.5 0.5 0.5"/></geometry>
    <material name="green"/></visual></link>
  <link name="arm"><visual><geometry><mesh filename="file:///x/share/rosorin_description/meshes/arm.stl"/></geometry>
    <material name=""><color rgba="1 0 0.5 1"/></material></visual></link>
  <link name="box"><visual><geometry><box size="1 1 1"/></geometry></visual></link>
  <link name="empty"/>
</robot>'''


def turn(axis, angle, xyz=(0, 0, 0)):
    m, (i, k) = np.eye(4), {'x': (1, 2), 'y': (2, 0), 'z': (0, 1)}[axis]
    m[i, i] = m[k, k] = math.cos(angle)
    m[k, i], m[i, k] = math.sin(angle), -math.sin(angle)
    m[:3, 3] = xyz
    return m


def rotation(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Description(unittest.TestCase):
    def test_parts_of_a_urdf(self):
        base, arm = rm.read_parts(URDF, '/vendor')
        self.assertEqual((base.link, base.mesh, base.color), ('base', '/vendor/meshes/a/base.stl', '#00ff00'))
        self.assertEqual((arm.link, arm.mesh, arm.color), ('arm', '/vendor/meshes/arm.stl', '#ff0080'))
        # Scaled by a half, turned to the left, moved
        np.testing.assert_allclose(rm.placement(base) @ [1, 0, 0, 1], [1, 2.5, 3, 1], atol=1e-6)

    def test_index_is_only_valid_with_all_files(self):
        with tempfile.TemporaryDirectory() as folder:
            self.assertIsNone(rm.read_index(folder))
            (Path(folder) / rm.INDEX).write_text('{"version": "1", "parts": [{"link": "a", "file": "a.stl", "color": ""}]}')
            self.assertIsNone(rm.read_index(folder))
            (Path(folder) / 'a.stl').write_bytes(b'')
            self.assertEqual(rm.read_index(folder)['version'], '1')

    @unittest.skipUnless(shutil.which('xacro') and rm.DESCRIPTION.exists() and 'Pro' in os.environ.get('MACHINE_TYPE', ''),
                         'needs ROS and the description of the robot')
    def test_model_of_this_robot(self):
        parts = rm.describe()
        self.assertEqual(len(parts), 16)
        self.assertEqual(parts[0].link, 'base_link')          # the view follows the first part
        self.assertTrue({f'link{i}' for i in range(1, 6)} | {'gripper_link', 'l_link', 'r_link'} <= {p.link for p in parts})

    @unittest.skipUnless(shutil.which('xacro') and Path(rm.SYSTEM_PYTHON).exists(), 'needs the system Python with Open3D')
    def test_conversion_is_done_once_and_again_after_a_change(self):
        with tempfile.TemporaryDirectory() as folder:
            mesh, out = Path(folder) / 'a.stl', Path(folder) / 'out'

            def write(size):
                corners = [(0, 0, 0), (size, 0, 0), (0, size, 0), (0, 0, size)]
                faces = [(0, 2, 1), (0, 1, 3), (0, 3, 2), (1, 2, 3)]
                mesh.write_bytes(bytes(80) + struct.pack('<I', 4) + b''.join(
                    struct.pack('<12fH', 0, 0, 0, *corners[a], *corners[b], *corners[c], 0) for a, b, c in faces))
            write(1.0)
            with mock.patch.object(rm, 'describe', lambda d: [rm.Part('a', str(mesh), '#ffffff', xyz=(0, 0, 5))]):
                first = rm.prepare(out)
                file = out / first['parts'][0]['file']
                data, made = file.read_bytes(), file.stat().st_mtime_ns
                v = np.frombuffer(data[84:], np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))['v'].reshape(-1, 3)
                self.assertEqual((v.min(0).tolist(), v.max(0).tolist()), ([0, 0, 5], [1, 1, 6]))
                self.assertEqual(rm.prepare(out), first)
                self.assertEqual(file.stat().st_mtime_ns, made)
                write(1.0)
                os.utime(mesh, ns=(1, 1))
                self.assertNotEqual(rm.prepare(out)['version'], first['version'])


class View(unittest.TestCase):
    def test_built_file_is_there_and_needs_no_internet(self):
        outside = [line[:80] for line in WorldView._esm.read_text().splitlines()
                   if re.match(r'import\b', line) or re.search(r'\bimport\(|^export .* from ', line)]
        self.assertEqual(outside, [])                              # everything is inside

    def test_poses_and_views(self):
        view, sent = WorldView(), []
        view.param.watch(lambda e: sent.append(e.name), ['poses', 'view'])
        view.set_poses([[1, 2, 3, 0, 0, 0, 1], [math.nan] * 7])
        view.set_poses([[1, 2, 3, 0, 0, 0, 1], [math.nan] * 7])    # the same: not sent again
        self.assertEqual(np.frombuffer(view.poses, '<f4')[:7].tolist(), [1, 2, 3, 0, 0, 0, 1])
        self.assertEqual(len(view.poses), 2 * 7 * 4)
        view.show_from('above')
        view.show_from('above')
        self.assertEqual(sent, ['poses', 'view', 'view'])


@unittest.skipIf(ww is None, 'needs ROS')
class Widget(unittest.TestCase):
    INDEX = {'version': 'v1', 'parts': [{'link': 'base', 'file': '0.stl', 'color': '#111111'},
                                        {'link': 'arm', 'file': '1.stl', 'color': '#222222'}]}

    def setUp(self):
        self.places, self.asked, self.frame = {'base': turn('z', 1.0, (1, 2, 0))}, [], 'odom'

        def lookup(frame, link):
            self.asked.append((frame, link))
            return self.places.get(link)
        self.source = types.SimpleNamespace(frame=lambda: self.frame, lookup=lookup)

    def model(self, prepare=None):
        model = ww.RobotModel(self.source, prepare or (lambda: self.INDEX))
        model.thread.join(5)
        return model

    def test_quaternion_of_all_rotations(self):
        for axis in 'xyz':
            for angle in (0, 0.3, -2, math.pi, 3.5):
                m = turn(axis, angle) @ turn('y', 0.4)
                np.testing.assert_allclose(rotation(ww.quaternion(m)), m[:3, :3], atol=1e-9)

    def test_robot_is_shown(self):
        widget = ww.WorldWidget(self.model())
        self.assertEqual(widget.view.parts[1], {'name': 'arm', 'url': 'robot_model/1.stl?v=v1', 'color': '#222222'})
        poses = np.frombuffer(widget.view.poses, '<f4').reshape(-1, 7)
        np.testing.assert_allclose(poses[0], [1, 2, 0, 0, 0, math.sin(0.5), math.cos(0.5)], atol=1e-4)
        self.assertTrue(np.isnan(poses[1]).all())                  # no pose of the arm: hidden, not at the origin
        self.assertEqual(widget.text.object, ww.IN_ODOM)

    def test_frame_changes_and_robot_gets_lost(self):
        widget, self.frame = ww.WorldWidget(self.model()), 'map'
        widget.model.KEEP = 0
        widget.update()
        self.assertEqual((self.asked[-1], widget.text.object), (('map', 'arm'), ww.IN_MAP))
        self.places.clear()
        widget.update()
        self.assertTrue(np.isnan(np.frombuffer(widget.view.poses, '<f4')).all())
        self.assertEqual(widget.text.object, ww.NO_ROBOT)

    def test_pages_share_the_poses_and_hidden_ones_ask_nothing(self):
        model = self.model()
        model.KEEP = 60
        ww.WorldWidget(model), ww.WorldWidget(model)
        self.assertEqual(len(self.asked), 2)
        hidden = ww.WorldWidget(model, shown=lambda: False)
        self.assertEqual((hidden.view.parts, hidden.view.poses), ([], b''))

    def test_page_opened_before_the_model_is_ready(self):
        ready = threading.Event()
        model = ww.RobotModel(self.source, lambda: ready.wait(5) and self.INDEX)
        widget = ww.WorldWidget(model)
        self.assertIn('Preparing', widget.text.object)
        ready.set()
        model.thread.join(5)
        widget.update()
        self.assertEqual(len(widget.view.parts), 2)

    def test_error_is_shown(self):
        def fail():
            raise RuntimeError('xacro: broken')
        self.assertIn('xacro: broken', ww.WorldWidget(self.model(fail)).text.object)

    def test_buttons(self):
        widget = ww.WorldWidget(self.model())
        widget.follow.value = False
        self.assertFalse(widget.view.follow)
        widget.above.clicks += 1
        self.assertTrue(widget.view.view.startswith('above'))


if __name__ == '__main__':
    unittest.main()
