"""The store of what is drawn into the map. No ROS, no browser."""
import json
import math
import tempfile
import unittest
from pathlib import Path

from jetauto_panel.navigation.annotations import AnnotationStore
from jetauto_panel.navigation.map_files import Refused


class Store(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.store = AnnotationStore(self.folder)

    def test_pose_list(self):
        a, b = self.store.add_pose(1, 2, 0), self.store.add_pose(3, 4, 3 * math.pi)
        self.assertAlmostEqual(abs(b.yaw), math.pi)
        for pose in (a, b, a):
            self.store.add_to_list(pose.id)
        self.assertEqual(self.store.move_in_list(1, -1), 0)
        self.assertEqual(self.store.pose_list, [b.id, a.id, a.id])
        self.assertEqual(self.store.move_in_list(0, -1), 0)
        self.store.remove_from_list(2)
        self.store.delete_pose(a.id)
        self.assertEqual((list(self.store.poses), self.store.pose_list), ([b.id], [b.id]))

    def test_unsaved_work_survives(self):
        pose = self.store.add_pose(1, 2, 0.5)
        self.store.add_to_list(pose.id)
        again = AnnotationStore(self.folder)
        self.assertEqual((again.poses, again.pose_list), ({pose.id: pose}, [pose.id]))
        self.assertNotEqual(again.add_pose(0, 0, 0).id, pose.id)

    def test_save_and_open(self):
        self.store.note_map('map', 0.05, [-3, -2.5])
        first = self.store.add_pose(1, 2, 0)
        self.store.save_as('room')
        self.assertFalse(self.store.path('current').exists())
        other = AnnotationStore(self.folder)
        other.open('room')
        self.assertEqual(other.poses, {first.id: first})
        self.assertEqual((other.map_info['frame'], other.warning), ('map', ''))
        data = json.loads(self.store.path('room').read_text())
        self.assertEqual((data['version'], data['name'], data['map']['resolution']), (1, 'room', 0.05))

    def test_never_overwritten(self):
        self.store.add_pose(1, 2, 0)
        self.store.save_as('room')
        before = self.store.path('room').read_text()
        other = AnnotationStore(self.folder)
        other.add_pose(5, 5, 0)
        for name in ('room', 'current', '../x', ''):
            with self.assertRaises(Refused):
                other.save_as(name)
        self.assertEqual(self.store.path('room').read_text(), before)

    def test_drawn_without_map(self):
        self.store.note_map('odom')
        self.store.add_pose(0, 0, 0)
        self.assertIn('without a map', AnnotationStore(self.folder).warning)

    def test_moved_into_a_new_map(self):
        pose = self.store.add_pose(1.0, 0.0, 0.0)
        self.store.add_area('rect', [[0, 0], [1, 1]])
        self.store.add_marker('object', 0.0, 2.0)
        self.store.save_as('room')
        saved = self.store.path('room').read_text()
        quarter = [[0, -1, 0, 5.0], [1, 0, 0, 6.0], [0, 0, 1, 0], [0, 0, 0, 1]]
        self.store.move(quarter)
        moved = next(iter(self.store.poses.values()))
        self.assertEqual((round(moved.x, 3), round(moved.y, 3), round(moved.yaw, 3)), (5.0, 7.0, 1.571))
        self.assertEqual([round(v, 3) for v in next(iter(self.store.areas.values())).points[1]], [5.0, 7.0])
        self.assertEqual(round(next(iter(self.store.markers.values())).x, 3), 3.0)
        self.assertEqual(self.store.name, 'current')
        self.assertEqual(self.store.path('room').read_text(), saved)          # the saved file is not changed

    def test_areas(self):
        rect = self.store.add_area('rect', [(2, 1), (0, 0)])
        self.assertEqual((rect.points, rect.size()), ([[2, 1], [0, 1], [0, 0], [2, 0]], 2.0))
        self.assertTrue(rect.contains(1, 0.5))
        self.assertFalse(rect.contains(1, 1.5))
        # a triangle drawn with many points keeps only its corners, roughly
        way = [(i / 50, 0) for i in range(51)] + [(1 - i / 100, i / 50) for i in range(1, 51)] + [(0, 0.5)]
        free = self.store.add_area('free', way)
        self.assertLess(len(free.points), 8)
        self.assertTrue(free.contains(0.3, 0.2))
        self.assertIsNone(self.store.add_area('rect', [(0, 0), (1, 0.01)]))
        self.assertIsNone(self.store.add_area('free', [(0, 0), (1, 0), (2, 0)]))
        self.store.rename_area(rect.id, '  kitchen ')
        self.store.rename_area(rect.id, ' ')
        again = AnnotationStore(self.folder)
        self.assertEqual([a.name for a in again.areas.values()], ['kitchen', free.name])
        self.assertNotIn(again.add_pose(0, 0, 0).id, again.areas)
        again.delete_area(rect.id)
        self.assertEqual(list(again.areas), [free.id])

    def test_markers_by_hand_and_from_a_detector(self):
        hand = self.store.add_marker('container', 1, 2)
        items = [dict(id='a', kind='object', x=0, y=0, label='sock'), dict(id='b', kind='container', x=1, y=1)]
        self.store.set_detections('cam', items)
        first = {m.key: m for m in self.store.markers.values() if m.source == 'cam'}
        revision = self.store.revision
        self.store.set_detections('cam', [dict(items[0], x=0.01), items[1]])       # hardly moved: nothing changes
        self.assertEqual(self.store.revision, revision)
        self.store.set_detections('cam', [dict(items[0], x=0.5), items[1]])
        self.assertEqual(self.store.markers[first['a'].id].x, 0.5)
        self.store.delete_marker(first['a'].id)
        again = AnnotationStore(self.folder)
        again.set_detections('cam', items)                                         # the deleted one stays deleted
        self.assertEqual(sorted(m.key for m in again.markers.values()), ['', 'b'])
        again.set_detections('cam', [])
        self.assertEqual(list(again.markers), [hand.id])

    def test_shapes_of_detections(self):
        square = [[0, 0], [0.1, 0], [0.1, 0.1], [0, 0.1]]
        item = dict(id=1, kind='container', x=0.05, y=0.05, outline=square, height=0.08, size=[0.1, 0.1])
        self.store.set_detections('search', [item, dict(item, id=2, x=1.0)])
        first, second = self.store.markers.values()
        self.assertTrue(first.contains(0.09, 0.09) and not first.contains(0.11, 0.09))
        revision = self.store.revision
        self.store.set_detections('search', [dict(item, size=[0.105, 0.1], height=0.085), dict(item, id=2, x=1.0)])
        self.assertEqual(self.store.revision, revision)                    # trembles only
        self.store.delete_marker(second.id)
        old_panel = json.loads(self.store.path('current').read_text())['markers']
        self.assertEqual(set(old_panel[0]), {'id', 'kind', 'x', 'y', 'label', 'source', 'key'})
        again = AnnotationStore(self.folder)
        self.assertEqual(again.markers, {first.id: first})
        self.assertEqual([m.key for m in again.deleted.values()], ['2'])
        again.move([[0, -1, 0, 5], [1, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])
        for point, expected in zip(again.markers[first.id].outline, [[5, 0], [5, 0.1], [4.9, 0.1], [4.9, 0]]):
            self.assertAlmostEqual(point[0], expected[0])
            self.assertAlmostEqual(point[1], expected[1])
        with self.assertRaises(Refused):
            again.set_detections('search', [dict(item, outline=[[0, float('nan')], [0, 1], [1, 1]])])

    def test_detections_do_not_mix_frames(self):
        text = '{"source": "search", "frame": "%s", "objects": [{"id": 1, "kind": "object", "x": 1, "y": 2}]}'
        self.store.apply_message(text % 'odom', 'odom')
        self.store.apply_message(text % 'map', 'map')              # nothing else is drawn: all are replaced
        self.assertEqual(self.store.map_info['frame'], 'map')
        self.store.add_marker('object', 0, 0)
        with self.assertRaises(Refused):
            self.store.apply_message(text % 'odom', 'odom')

    def test_bad_detections(self):
        ok = '{"source": "cam", "frame": "map", "objects": [{"id": 1, "kind": "object", "x": 1, "y": 2}]}'
        self.store.apply_message(ok, 'map')
        before = dict(self.store.markers)
        for text, frame in ((ok, 'odom'), ('nonsense', 'map'), ('[1]', 'map'), (ok.replace('object"', 'cat"'), 'map'),
                            (ok.replace('"x": 1', '"x": NaN'), 'map'), (ok.replace('"cam"', '"manual"'), 'map')):
            with self.assertRaises(Refused, msg=text):
                self.store.apply_message(text, frame)
        self.assertEqual(self.store.markers, before)

    def test_new_mapping(self):
        store = AnnotationStore(self.folder, self.folder / 'copies')
        self.assertIsNone(store.new_mapping())
        store.set_detections('cam', [dict(id=1, kind='object', x=0, y=0)])
        self.assertFalse(store.unsaved)                        # it will be seen again
        store.add_pose(1, 2, 0)
        self.assertTrue(store.unsaved)
        copy = store.new_mapping()
        self.assertEqual(len(json.loads(copy.read_text())['poses']), 1)
        self.assertEqual((store.poses, store.markers), ({}, {}))
        store.add_pose(3, 4, 0)
        store.save_as('room')
        self.assertIsNone(store.new_mapping())                 # it is saved already
        self.assertEqual((store.name, store.poses), ('current', {}))
        self.assertEqual(len(json.loads(store.path('room').read_text())['poses']), 1)

    def test_broken_files(self):
        self.store.path('bad').write_text('{"version": 1')
        pose = self.store.add_pose(1, 1, 0)
        for name in ('bad', 'missing'):
            with self.assertRaises(Refused):
                self.store.open(name)
        self.assertEqual(self.store.poses, {pose.id: pose})
        self.store.path('current').write_text('nonsense')
        again = AnnotationStore(self.folder)
        self.assertIn('cannot be read', again.warning)
        self.assertEqual(self.store.path('current').with_suffix('.broken').read_text(), 'nonsense')


if __name__ == '__main__':
    unittest.main()
