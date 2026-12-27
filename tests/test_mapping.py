"""Starting, stopping and saving of the mapping, with simulated programs, files in a temporary folder and a simulated arm.
Nothing real is started, moved or saved."""
import json
import os
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from helpers import FakeArm, FakeJoints, IMAGING
from jetauto_panel.navigation.annotations import AnnotationStore
from jetauto_panel.navigation.map_files import MapFiles, Refused
from test_map import grid

try:
    from jetauto_panel.arm.mover import MotionError
    from jetauto_panel.grip import grip_widget as gw
    from jetauto_panel.navigation import mapping_services as ms
    from jetauto_panel.navigation.mapping_widget import MappingWidget
except ImportError:
    ms = None

CELLS = np.array([[0, 0, 100], [-1, 0, 50]])


class Folders(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        (self.folder / 'maps').mkdir()
        (self.folder / 'ros').mkdir()
        self.files = MapFiles(self.folder / 'maps', self.folder / 'ros')

    def database(self, content=b'first', age=100):
        self.files.database.write_bytes(content)
        os.utime(self.files.database, (time.time() - age,) * 2)


class Files(Folders):
    def test_save(self):
        self.files.save('room', grid(CELLS, x=-1.5, y=2.0))
        head, pixels = (self.folder / 'maps/room.pgm').read_bytes().split(b'255\n', 1)
        self.assertEqual(head, b'P5\n3 2\n')
        self.assertEqual(list(pixels), [205, 254, 205, 254, 254, 0])      # largest y first
        text = (self.folder / 'maps/room.yaml').read_text()
        self.assertIn('image: room.pgm\n', text)
        self.assertIn('resolution: 0.05\n', text)
        self.assertIn('origin: [-1.5, 2, 0]\n', text)

    def test_never_overwrites(self):
        for existing in ('maps/room.pgm', 'maps/room.yaml', 'ros/rtabmap_maps/room.db'):
            path = self.folder / existing
            path.parent.mkdir(exist_ok=True)
            path.write_text('old')
            with self.assertRaisesRegex(Refused, 'already'):
                self.files.save('room', grid(CELLS))
            self.assertEqual(path.read_text(), 'old')
            path.unlink()
            self.assertEqual(list((self.folder / 'maps').iterdir()), [])

    def test_names(self):
        for name in ('', ' ', '../x', 'a/b', 'a b', 'ä', 'x' * 61):
            with self.assertRaises(Refused):
                self.files.save(name, grid(CELLS))
        with self.assertRaisesRegex(Refused, 'no map'):
            self.files.save('room', None)

    def test_save_with_database(self):
        with self.assertRaises(Refused):                    # no database: nothing half saved
            self.files.save('room', grid(CELLS), with_database=True)
        self.assertEqual(list((self.folder / 'maps').iterdir()), [])
        self.database()
        written = self.files.save('room', grid(CELLS), with_database=True)
        self.assertEqual(len(written), 3)
        self.assertEqual((self.folder / 'ros/rtabmap_maps/room.db').read_bytes(), b'first')

    def test_backup(self):
        self.assertIsNone(self.files.back_up_database())
        self.database()
        copy = self.files.back_up_database()
        self.assertEqual(copy.read_bytes(), b'first')
        self.assertIsNone(self.files.back_up_database())                   # there is a copy already
        self.database(b'other')                                            # same size and second, other time
        os.utime(self.files.database, ns=(1, copy.stat().st_mtime_ns + 1))
        second = self.files.back_up_database()
        self.assertNotEqual(second, copy)
        self.assertEqual((copy.read_bytes(), second.read_bytes()), (b'first', b'other'))

    def test_no_backup_of_what_is_saved(self):
        self.database()
        self.files.save('room', grid(CELLS), with_database=True)
        self.assertIsNone(self.files.back_up_database())


class FakeSource:
    def __init__(self):
        self.map_msg, self.map_number, self.mapping, self.scan = None, 0, False, True

    def frame(self):
        return 'map' if self.mapping else 'odom'

    def has_scan(self):
        return self.scan

    def forget_map(self):
        self.map_msg, self.map_number = None, self.map_number + 1

    def new_map(self, cells=CELLS):
        self.map_msg, self.map_number = grid(cells), self.map_number + 1


@unittest.skipIf(ms is None, 'ROS 2 is not sourced')
class Start(Folders):
    PROGRAM = 'import time; time.sleep(60)'

    def setUp(self):
        super().setUp()
        self.log, self.commands, self.processes = [], [], []
        log = mock.patch.object(ms, 'LOG', str(self.folder / 'mapping.log'))    # not the one of a running panel
        log.start()
        self.addCleanup(log.stop)
        self.source = FakeSource()
        self.others = []
        self.mapping = self.make()
        self.addCleanup(lambda: self.mapping.stop(wait=True))

    def make(self, take_arm=None):
        def popen(command, **kwargs):
            self.commands.append(command)
            self.log.append('program')
            self.processes.append(subprocess.Popen([sys.executable, '-c', self.PROGRAM], **kwargs))
            return self.processes[-1]

        def arm():
            self.log.append('arm')
            return lambda: self.log.append('arm back')
        return ms.Mapping(self.source, self.files, take_arm=take_arm or arm, before=lambda: self.log.append('before'),
                          after=lambda: self.log.append('after'), programs=lambda: self.others, popen=popen)

    def wait_for(self, state, seconds=8.0):
        end = time.monotonic() + seconds
        while self.mapping.state != state and time.monotonic() < end:
            time.sleep(0.02)
        self.assertEqual(self.mapping.state, state, self.mapping.text)

    def run_mapping(self, mode):
        self.mapping.start(mode)
        end = time.monotonic() + 5
        while not self.processes and time.monotonic() < end:
            time.sleep(0.02)
        self.source.new_map()
        self.wait_for(ms.RUNNING)

    def test_2d(self):
        self.run_mapping('2D')
        self.assertTrue(self.commands[0][2].endswith('include/slam_base.launch.py'))
        self.mapping.save('room')
        time.sleep(0.5)
        self.assertIn('Saved', self.mapping.text)            # is not replaced by "runs"
        self.assertFalse(self.mapping.unsaved)
        self.mapping.stop(wait=True)
        self.assertEqual(self.mapping.state, ms.IDLE)
        self.assertIsNotNone(self.processes[0].returncode)
        self.assertEqual(self.log, ['before', 'program', 'after'])      # the arm is not touched
        self.assertNotIn('not saved', self.mapping.text)

    def test_3d_order_and_backup(self):
        self.database()
        self.run_mapping('3D')
        self.assertTrue(self.commands[0][2].endswith('include/rtabmap.launch.py'))
        self.assertEqual(len(list(self.files.backups.iterdir())), 1)
        with self.assertRaisesRegex(Refused, 'stop'):
            self.mapping.save('room')
        self.mapping.stop(wait=True)
        self.assertEqual(self.log, ['arm', 'before', 'program', 'arm back', 'after'])
        self.assertIn('not saved', self.mapping.text)
        self.mapping.save('room')
        self.assertTrue((self.files.databases / 'room.db').exists())

    def test_no_backup_no_start(self):
        self.database()
        self.files.backups.write_text('a file where the folder should be')
        self.mapping.start('3D')
        self.mapping.thread.join(5)
        self.assertEqual((self.log, self.processes), ([], []))
        self.assertIn('not started', self.mapping.text)
        self.assertEqual(self.files.database.read_bytes(), b'first')

    def test_arm_does_not_get_there(self):
        def arm():
            raise Refused('The arm is busy')
        self.mapping = self.make(arm)
        self.mapping.start('3D')
        self.mapping.thread.join(5)
        self.assertEqual((self.log, self.processes), ([], []))
        self.assertIn('The arm is busy', self.mapping.text)
        self.assertEqual(self.mapping.state, ms.IDLE)

    def test_stopped_while_the_arm_moves(self):
        there, stopped = threading.Event(), []

        def arm():
            there.wait(5)
            return lambda: self.log.append('arm back')
        self.mapping = self.make(arm)
        self.mapping.stop_arm = lambda: (stopped.append(1), there.set())
        self.mapping.start('3D')
        self.mapping.stop(wait=True)
        self.assertEqual((stopped, self.log, self.processes), ([1], ['arm back'], []))

    def test_refused(self):
        self.source.scan = False
        with self.assertRaisesRegex(Refused, 'lidar'):
            self.mapping.start('2D')
        self.source.scan, self.others = True, ['rtabmap']
        with self.assertRaisesRegex(Refused, 'rtabmap'):
            self.mapping.start('2D')
        self.others, self.source.mapping = [], True
        with self.assertRaisesRegex(Refused, 'another computer'):
            self.mapping.start('2D')
        self.source.mapping = False
        self.run_mapping('2D')
        with self.assertRaisesRegex(Refused, 'already'):
            self.mapping.start('3D')

    def test_program_ends_by_itself(self):
        self.PROGRAM = 'raise SystemExit(3)'
        self.mapping.start('3D')
        self.mapping.thread.join(8)
        self.assertIn('ended by itself (code 3)', self.mapping.text)
        self.assertEqual(self.log[-2:], ['arm back', 'after'])

    def test_one_program_crashes(self):
        self.PROGRAM = ('import time; print("[ERROR] [rtabmap-2]: process has died [pid 1, exit code -6]", flush=True); '
                        'time.sleep(60)')
        self.mapping.start('3D')
        self.mapping.thread.join(8)
        self.assertIn('"rtabmap" has crashed', self.mapping.text)
        self.assertEqual(self.mapping.state, ms.IDLE)
        self.assertIsNotNone(self.processes[0].returncode)

    def test_children_are_stopped(self):
        # like a launch file whose program does not react to Ctrl+C
        self.PROGRAM = ('import subprocess, sys, time; p = subprocess.Popen([sys.executable, "-c", "import signal, time; '
                        'signal.signal(2, signal.SIG_IGN); time.sleep(60)"]); print(p.pid, flush=True); time.sleep(60)')
        self.run_mapping('2D')
        time.sleep(0.5)
        child = int(Path(ms.LOG).read_text().split()[0])
        self.mapping.stop(wait=True)
        time.sleep(0.2)
        state = Path(f'/proc/{child}/stat')
        self.assertTrue(not state.exists() or state.read_text().split()[2] == 'Z')

    def test_buttons(self):
        w = MappingWidget(self.mapping)
        self.assertTrue(w.stop_button.disabled and w.save_button.disabled)
        w.ask('3D')                                          # moves the arm: asks first
        self.assertTrue(w.confirm.visible)
        self.assertIn('arm moves', w.question.object)
        w.close_question()
        self.assertEqual((self.log, self.mapping.state), ([], ms.IDLE))
        w.ask('2D')                                          # nothing to lose: starts
        self.assertNotEqual(self.mapping.state, ms.IDLE)
        self.source.new_map()
        self.mapping.stop(wait=True)
        self.source.new_map()
        w.ask('2D')                                          # would replace the map: asks
        self.assertIn('not saved', w.question.object)
        self.assertEqual(self.mapping.state, ms.IDLE)
        w.name_input.value = 'a b'
        w.save()
        self.assertIn('Not saved', w.text.object)


@unittest.skipIf(ms is None, 'ROS 2 is not sourced')
@unittest.skipIf(ms is None, 'needs ROS')
class Drawings(Folders):
    """What is drawn into the map goes with it."""

    def setUp(self):
        super().setUp()
        self.store = AnnotationStore(self.files.maps, self.files.annotation_backups)
        self.source = types.SimpleNamespace(map_msg=grid(CELLS, x=-1.0, y=2.0))
        self.mapping = ms.Mapping(self.source, self.files, annotations=self.store)

    def test_saved_with_the_map(self):
        self.store.add_pose(1, 2, 0)
        self.mapping.save('room')
        saved = self.files.maps / 'room.annotations.json'
        self.assertIn(str(saved), self.mapping.text)
        self.assertEqual(json.loads(saved.read_text())['map'], dict(frame='map', resolution=0.05, origin=[-1.0, 2.0]))
        self.assertFalse(self.store.unsaved)

    def test_names_taken_by_drawings(self):
        (self.files.maps / 'old.annotations.json').write_text('old')
        for name in ('old', 'current'):
            with self.assertRaises(Refused):
                self.mapping.save(name)
        self.assertEqual([p.name for p in self.files.maps.iterdir()], ['old.annotations.json'])

    def test_question_before_a_new_mapping(self):
        widget = MappingWidget(self.mapping)
        self.mapping.saved = self.source.map_msg                # the map is saved
        self.store.add_pose(1, 2, 0)
        widget.ask('2D')
        self.assertTrue(widget.confirm.visible)
        self.assertIn('not saved', widget.question.object)


@unittest.skipIf(ms is None, 'needs ROS')
class Park(unittest.TestCase):
    POSE = (500, 750, 0, 375, 500)

    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        config = os.path.join(folder.name, 'config.json')
        with open(config, 'w') as f:
            f.write('{"imaging_pose": %s, "correction_mm": [0, 0, 0]}' % list(IMAGING))
        self.arm, self.joints = FakeArm(), FakeJoints()
        self.grip = gw.GripWidget(self.arm, self.joints, config)

    def test_keeps_the_arm(self):
        release = self.grip.park(self.POSE, '3D mapping')
        np.testing.assert_allclose([self.arm.pos[i] for i in range(1, 6)], self.POSE, atol=8)
        self.assertTrue(self.joints.paused)
        sent = len(self.arm.log)
        self.assertFalse(self.grip.run('imaging', self.grip.go_imaging))
        self.grip.stop()                                    # STOP does not give the arm back
        time.sleep(0.3)
        self.assertEqual(len(self.arm.log), sent)
        self.assertTrue(self.joints.paused)
        release()
        self.assertTrue(self.grip.busy.acquire(timeout=3))
        self.assertFalse(self.joints.paused)
        self.assertEqual(self.joints.shown[2], 750)

    def test_stop_on_the_way(self):
        threading.Timer(0.6, self.grip.stop).start()
        with self.assertRaisesRegex(MotionError, 'stopped'):
            self.grip.park(self.POSE, '3D mapping')
        self.assertTrue(self.grip.busy.acquire(timeout=3))
        self.assertFalse(self.joints.paused)
        self.assertLess(self.arm.pos[2], 740)

    def test_busy(self):
        self.grip.busy.acquire()
        with self.assertRaisesRegex(gw.Refused, 'busy'):
            self.grip.park(self.POSE, '3D mapping')


if __name__ == '__main__':
    unittest.main()
