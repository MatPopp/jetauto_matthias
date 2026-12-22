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

from jetauto_panel.navigation import conversions as conv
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


    def test_cloud_and_floor_blocks(self):
        view = WorldView()
        view.set_cloud([[1, 2, 3], [4, 5, 6]], [[255, 0, 0], [0, 128, 0]])
        self.assertEqual(len(view.cloud), 2 * 15)
        self.assertEqual(np.frombuffer(view.cloud[:24], '<f4').tolist(), [1, 2, 3, 4, 5, 6])
        self.assertEqual(list(view.cloud[24:]), [255, 0, 0, 0, 128, 0])
        view.set_cloud()
        self.assertEqual(view.cloud, b'')
        view.set_floor(np.array([[0, 100, 101], [1, 2, 3]], np.uint8), -1, -2, 0.75, 0.5)
        self.assertEqual(np.frombuffer(view.floor[:24], '<f4').tolist(), [3, 2, -1, -2, 0.75, 0.5])
        self.assertEqual(list(view.floor[24:]), [0, 100, 101, 1, 2, 3])
        view.set_floor()
        self.assertEqual(view.floor, b'')


def cloud_msg(points, colors=None, step=32):
    """Like RTAB-Map: x, y, z, a gap, rgb, a gap."""
    rows = np.zeros((len(points), step), np.uint8)
    rows[:, :12] = np.asarray(points, '<f4').view(np.uint8).reshape(-1, 12)
    names = [('x', 0), ('y', 4), ('z', 8)]
    if colors is not None:
        rows[:, 16:19] = np.asarray(colors, np.uint8)[:, ::-1]                  # blue, green, red
        names.append(('rgb', 16))
    return types.SimpleNamespace(fields=[types.SimpleNamespace(name=n, offset=o) for n, o in names], is_bigendian=False,
                                 height=1, width=len(points), point_step=step, row_step=step * len(points),
                                 data=rows.tobytes())


class Cloud(unittest.TestCase):
    def test_points_and_colors(self):
        cloud = conv.cloud(cloud_msg([(1, 2, 3), (math.nan, 0, 0), (-1, 0, 0.5)], [(10, 20, 30), (1, 1, 1), (250, 0, 5)]))
        self.assertEqual(cloud.points.tolist(), [[1, 2, 3], [-1, 0, 0.5]])
        self.assertEqual(cloud.colors.tolist(), [[10, 20, 30], [250, 0, 5]])

    def test_without_colors_and_empty(self):
        self.assertEqual(conv.cloud(cloud_msg([(1, 2, 3)])).colors.tolist(), [[200, 200, 200]])
        self.assertEqual(conv.cloud(cloud_msg(np.empty((0, 3)))).points.shape, (0, 3))

    def test_thinned_evenly(self):
        x, y = np.meshgrid(np.arange(200) * 0.05, np.arange(200) * 0.05)
        points = np.stack([x.ravel(), y.ravel(), 0 * x.ravel()], axis=1)
        cloud = conv.cloud(cloud_msg(points), most=10000)
        self.assertEqual(cloud.received, 40000)
        self.assertTrue(4000 < len(cloud.points) <= 10000)
        # every part of the area keeps its share
        parts = np.histogram2d(cloud.points[:, 0], cloud.points[:, 1], bins=4, range=[[0, 10], [0, 10]])[0]
        self.assertLess(parts.max(), 1.3 * parts.min())

    def test_scan_at_the_height_of_the_lidar(self):
        scan = types.SimpleNamespace(ranges=[1.0, math.inf], angle_min=0.0, angle_increment=0.1, range_min=0.1, range_max=9.0)
        np.testing.assert_allclose(conv.scan_points_3d(scan, turn('z', math.pi / 2, (1, 0, 0.13))), [[1, 1, 0.13]], atol=1e-9)


@unittest.skipIf(ww is None, 'needs ROS')
class Source(unittest.TestCase):
    """The real MapSource, but without a ROS network: messages are handed to it directly."""
    @classmethod
    def setUpClass(cls):
        import rclpy
        from jetauto_panel.navigation.map_source import MapSource
        cls.context = rclpy.context.Context()
        rclpy.init(context=cls.context)
        with mock.patch.object(rclpy.node, 'get_default_context', lambda: cls.context):
            cls.source = MapSource()

    @classmethod
    def tearDownClass(cls):
        cls.source.destroy_node()
        cls.context.try_shutdown()

    def raw(self, points, sec):
        from rclpy.serialization import serialize_message
        from sensor_msgs.msg import PointCloud2, PointField
        m, msg = cloud_msg(points), PointCloud2()
        msg.header.stamp.sec, msg.header.frame_id = sec, 'map'
        msg.fields = [PointField(name=f.name, offset=f.offset, datatype=7, count=1) for f in m.fields]
        msg.height, msg.width, msg.point_step, msg.row_step, msg.data = 1, m.width, m.point_step, m.row_step, m.data
        return serialize_message(msg)

    def test_cloud_is_new_only_if_the_points_are(self):
        self.source.on_cloud(self.raw([(1, 2, 3)], 5))
        number, cloud = self.source.cloud()
        self.assertEqual(cloud.points.tolist(), [[1, 2, 3]])
        self.source.on_cloud(self.raw([(1, 2, 3)], 6))
        self.assertEqual(self.source.cloud()[0], number)
        self.source.on_cloud(self.raw([(1, 2, 4)], 7))
        self.assertGreater(self.source.cloud()[0], number)
        self.source.forget_map()
        self.assertIsNone(self.source.cloud()[1])


@unittest.skipIf(ww is None, 'needs ROS')
class Widget(unittest.TestCase):
    INDEX = {'version': 'v1', 'parts': [{'link': 'base', 'file': '0.stl', 'color': '#111111'},
                                        {'link': 'arm', 'file': '1.stl', 'color': '#222222'}]}

    def setUp(self):
        self.places, self.asked, self.frame = {'base': turn('z', 1.0, (1, 2, 0))}, [], 'odom'

        def lookup(frame, link):
            self.asked.append((frame, link))
            return self.places.get(link)
        self.cloud, self.image = (0, None), (0, None)
        self.source = types.SimpleNamespace(
            frame=lambda: self.frame, lookup=lookup, cloud=lambda: self.cloud, map_image=lambda: self.image,
            scan_in=lambda frame, flat: np.array([[1.0, 1.0, 0.13]]))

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
        self.assertEqual((self.asked[-1], widget.text.object), (('map', 'arm'), f'{ww.IN_MAP}\n{ww.NO_CLOUD}'))
        self.places.clear()
        widget.update()
        self.assertTrue(np.isnan(np.frombuffer(widget.view.poses, '<f4')).all())
        self.assertEqual(widget.text.object, ww.NO_ROBOT)

    def mapping(self):
        self.frame = 'map'
        self.cloud = (1, conv.Cloud(np.zeros((5, 3), np.float32), np.zeros((5, 3), np.uint8), 5))
        self.image = (1, conv.MapImage(np.zeros((4, 6), np.uint8), 0, 0, 0.3, 0.2))
        widget = ww.WorldWidget(self.model())
        widget.model.KEEP = 0
        return widget

    def test_cloud_is_shown_and_renewed_every_two_seconds(self):
        widget = self.mapping()
        self.assertEqual(len(widget.view.cloud), 5 * 15)
        self.assertIn('5 3D points', widget.text.object)
        self.cloud = (2, conv.Cloud(np.ones((7, 3), np.float32), np.ones((7, 3), np.uint8), 9))
        widget.update()
        self.assertEqual(len(widget.view.cloud), 5 * 15)
        for _ in range(ww.WorldWidget.MAP_EVERY):
            widget.update()
        self.assertEqual(len(widget.view.cloud), 7 * 15)
        self.assertIn('of 9, thinned', widget.text.object)

    def test_lidar_and_floor_can_be_switched(self):
        widget = self.mapping()
        self.assertEqual((widget.view.scan, widget.view.floor), (b'', b''))
        widget.lidar.value = widget.floor.value = True
        widget.update()
        self.assertEqual((len(widget.view.scan), len(widget.view.floor)), (12, 24 + 24))
        widget.lidar.value = widget.floor.value = False
        widget.update()
        self.assertEqual((widget.view.scan, widget.view.floor), (b'', b''))
        widget.colors.value = ww.HEIGHT
        self.assertEqual(widget.view.cloud_colors, 'height')

    def test_after_the_mapping_the_map_or_the_robot_is_shown(self):
        widget, self.frame = self.mapping(), 'odom'
        widget.lidar.value = True
        widget.update()
        self.assertEqual((widget.text.object, widget.view.scan, len(widget.view.cloud)), (ww.ENDED, b'', 75))
        self.assertTrue(np.isnan(np.frombuffer(widget.view.poses, '<f4')).all())
        widget.colors.value = ww.OFF
        widget.update()
        self.assertEqual((widget.text.object, len(widget.view.scan)), (ww.IN_ODOM, 12))
        self.assertFalse(np.isnan(np.frombuffer(widget.view.poses, '<f4')[:7]).any())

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
