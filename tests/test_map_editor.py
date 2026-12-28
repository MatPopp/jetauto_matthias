"""Menu, buttons and drag results of the map editor, and the driving of the demo. No ROS runs, no browser."""
import math
import unittest

try:
    from jetauto_panel.navigation import map_demo
    from jetauto_panel.navigation.annotations import AnnotationStore
    from jetauto_panel.navigation.map_editor import MapEditor
    from jetauto_panel.navigation.map_files import Refused
    from jetauto_panel.navigation.map_widget import MapWidget
except ImportError:
    map_demo = None


@unittest.skipIf(map_demo is None, 'needs ROS and Panel')
class Editor(unittest.TestCase):
    def setUp(self):
        self.now = 0.0
        self.source = map_demo.DemoSource(lambda: self.now)
        self.store = AnnotationStore()
        self.editor = MapEditor(MapWidget(self.source), self.store, move=self.source.goto, stop=self.source.stop)

    def wait(self, seconds):
        self.now += seconds
        self.source.step()

    def test_drag_menu_and_list(self):
        self.editor.request.data = dict(action=['new'], id=[-1], x=[1.0], y=[0.5], yaw=[math.pi / 2], n=[1])
        pose, = self.store.poses.values()
        self.assertEqual((pose.x, pose.y, self.editor.selected), (1.0, 0.5, pose.id))
        self.assertEqual(self.editor.poses.data['id'], [pose.id])
        self.editor.handle('list', pose.id)
        self.assertEqual(self.editor.poses.data['label'], ['1'])
        self.assertEqual(list(self.editor.entries.options), ['1. Pose 1'])
        self.editor.handle('delete', pose.id)
        self.assertEqual((self.store.poses, self.editor.poses.data['id'], self.editor.entries.options), ({}, [], {}))
        self.editor.handle('delete', pose.id)          # already deleted on another page: nothing happens

    def test_filling_the_list_selects_nothing(self):
        a, b = self.store.add_pose(1, 1, 0), self.store.add_pose(2, 1, 0)
        self.editor.handle('list', a.id)
        self.editor.handle('list', b.id)
        self.editor.entries.value = [1]
        self.editor.remove()                           # takes b out of the list
        self.assertEqual((self.editor.selected, self.store.pose_list), (b.id, [a.id]))

    def test_new_page_with_a_list_chooses_nothing(self):
        pose = self.store.add_pose(1, 1, 0)
        self.store.add_to_list(pose.id)
        editor = MapEditor(MapWidget(self.source), self.store, move=self.source.goto)
        editor.panel().get_root()                      # as when a browser opens the page
        self.assertEqual((editor.entries.value, editor.selected), ([], None))

    def test_right_drag_menu(self):
        def choose(action, x, y):
            self.editor.request.data = dict(action=[action], id=[-1], x=[x], y=[y], yaw=[0.0], n=[1])
        choose('new_list', 1.3, -1.0)
        pose, = self.store.poses.values()
        self.assertEqual(self.store.pose_list, [pose.id])
        choose('new_move', 1.3, -0.8)
        self.assertEqual(len(self.store.poses), 2)
        self.assertIn('Moving to', self.editor.message.object)

    def test_areas(self):
        self.editor.drawn.data = dict(kind=['rect'], points=[[[0.0, 0.0], [2.0, 1.0]]], n=[1])
        outer, = self.store.areas.values()
        self.assertEqual((self.editor.selected, self.editor.areas.data['id']), (outer.id, [outer.id]))
        self.assertTrue(self.editor.rename_row.visible)
        self.assertTrue(self.editor.list_button.disabled)
        inner = self.store.add_area('rect', [(0.2, 0.2), (0.8, 0.8)])
        self.editor.tap(0.5, 0.5)                      # the smaller one
        self.assertEqual(self.editor.selected, inner.id)
        self.editor.tap(1.5, 0.5)
        self.assertEqual(self.editor.selected, outer.id)
        self.editor.renamed.data = dict(id=[inner.id], name=['shelf'], n=[2])
        self.assertIn('shelf', self.editor.areas.data['name'])
        self.editor.handle('delete', outer.id)
        self.assertEqual(list(self.store.areas), [inner.id])
        self.editor.add_area('rect', [(0, 0), (0.01, 0.01)])
        self.assertEqual(self.editor.message.object, 'Too small for an area.')

    def test_markers(self):
        area = self.store.add_area('rect', [(0, 0), (2, 2)])
        self.editor.handle('container_here', area.id, 0.5, 0.5)       # menu inside an area
        self.editor.handle('object_here', -1, 1.5, 0.5)
        box, thing = self.store.markers.values()
        self.assertEqual((box.kind, thing.kind, self.editor.selected), ('container', 'object', thing.id))
        self.assertEqual(self.editor.markers.data['shape'], ['square', 'circle'])
        self.editor.tap(0.52, 0.5)                                    # the marker before the area around it
        self.assertEqual(self.editor.selected, box.id)
        self.assertFalse(self.editor.delete_button.disabled)
        self.assertFalse(self.editor.rename_row.visible)
        self.editor.handle('delete', box.id)
        self.assertEqual(list(self.store.markers), [thing.id])

    def test_outline_of_a_find(self):
        self.store.set_detections('search', [
            dict(id=1, kind='container', x=1.0, y=1.0, height=0.12, size=[0.8, 0.6],
                 outline=[[0.6, 0.7], [1.4, 0.7], [1.4, 1.3], [0.6, 1.3]]), dict(id=2, kind='object', x=3, y=3)])
        self.editor.update()
        self.assertEqual(self.editor.markers.data['xs'], [[0.6, 1.4, 1.4, 0.6], []])
        self.assertLess(*self.editor.markers.data['size'])            # the outline shows how large it is
        self.editor.tap(1.35, 1.25)                                   # far from the middle, but inside
        self.assertEqual(self.editor.selected, min(self.store.markers))
        self.assertIn('80 x 60 cm, 12 cm high', self.editor.title.object)

    def test_put_into_closest_container(self):
        asked = []
        self.editor.put_away = asked.append
        self.store.set_detections('search', [dict(id=1, kind='object', x=1, y=1), dict(id=2, kind='container', x=2, y=1)])
        self.editor.update()
        self.assertEqual(self.editor.markers.data['kind'], ['object', 'container'])        # which menu it gets
        thing = next(iter(self.store.markers.values()))
        self.editor.handle('put_away', thing.id)
        self.assertEqual(asked, [thing])

        def refuse(marker):
            raise Refused('There is no container in the map')
        self.editor.put_away = refuse
        self.editor.handle('put_away', thing.id)
        self.assertIn('no container', self.editor.message.object)

    def test_tidy_area(self):
        asked = []
        area = self.store.add_area('rect', [(0, 0), (2, 2)])
        self.editor.tidy = asked.append
        self.editor.handle('tidy', area.id)
        self.assertEqual(asked, [area])
        thin = self.editor.areas.data['width']
        self.store.show_tidied(area.id)
        self.editor.update()
        self.assertGreater(self.editor.areas.data['width'], thin)

        def refuse(area):
            raise Refused('There is no container in the map')
        self.editor.tidy = refuse
        self.editor.handle('tidy', area.id)
        self.assertIn('no container', self.editor.message.object)

    def test_tap(self):
        pose = self.store.add_pose(1, 1, math.pi / 2)
        self.editor.tap(1.02, 1.3)                     # on the arrow, above its start
        self.assertEqual(self.editor.selected, pose.id)
        self.editor.tap(1.3, 1.0)
        self.assertIsNone(self.editor.selected)

    def test_add_here_looks_away_from_the_robot(self):
        self.editor.handle('here', -1, 1.3, 1.0)       # the robot starts at (1.3, 0)
        pose, = self.store.poses.values()
        self.assertAlmostEqual(pose.yaw, math.pi / 2, places=2)
        self.assertEqual(self.store.map_info['frame'], 'map')

    def test_move(self):
        pose = self.store.add_pose(1.3, -1.0, math.pi)
        self.editor.handle('move', pose.id)
        self.wait(30)
        x, y, yaw = self.source.at
        self.assertAlmostEqual(x, 1.3)
        self.assertAlmostEqual(y, -1.0)
        self.assertAlmostEqual(math.remainder(yaw - math.pi, 2 * math.pi), 0)

    def test_move_refused_through_furniture(self):
        pose = self.store.add_pose(-1.3, 0.0, 0)       # the box in the middle is in the way
        with self.assertRaises(Refused):
            self.source.goto(pose)
        self.editor.handle('move', pose.id)
        self.assertIn('in the straight way', self.editor.message.object)

    def test_stop(self):
        self.source.goto(self.store.add_pose(1.3, -1.0, 0))
        self.wait(3)
        self.source.stop()
        self.wait(0.2)
        here = self.source.at
        self.wait(10)
        self.assertEqual(self.source.at, here)

    def test_without_driving(self):
        editor = MapEditor(MapWidget(self.source), self.store)
        pose = self.store.add_pose(1, 1, 0)
        editor.tap(1.1, 1.0)
        self.assertTrue(editor.move_button.disabled)
        editor.handle('move', pose.id)
        self.assertEqual(editor.message.object, '')


if __name__ == '__main__':
    unittest.main()
