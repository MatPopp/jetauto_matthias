"""The Python side of panels/camera_crosshair.py. The part in the browser is checked by hand, see
feature_definitions/click_to_grip.md, step 1."""
import json
import unittest

from jetauto_panel.panels.camera_crosshair import CameraCrosshair


class Crosshair(unittest.TestCase):
    def test_nothing_at_the_start(self):
        camera = CameraCrosshair(src='http://localhost/x.jpg')
        self.assertIsNone(camera.crosshair_position)
        self.assertIsNone(camera.clicked_position)

    def test_set_move_and_remove(self):
        camera = CameraCrosshair()
        camera.set_crosshair(320, 200)
        self.assertEqual(camera.crosshair_position, (320.0, 200.0))
        camera.set_crosshair(10.5, 399, color='#00ff00', label='target')
        self.assertEqual(camera.crosshair_position, (10.5, 399.0))
        self.assertEqual(json.loads(camera.crosshair), {'x': 10.5, 'y': 399.0, 'color': '#00ff00', 'label': 'target'})
        camera.clear_crosshair()
        self.assertIsNone(camera.crosshair_position)

    def test_line(self):
        camera = CameraCrosshair()
        camera.set_line([(1, 2), (3.5, 4)], color='#ff40ff')
        self.assertEqual(json.loads(camera.line), {'points': [[1.0, 2.0], [3.5, 4.0]], 'color': '#ff40ff'})
        camera.clear_line()
        self.assertEqual(camera.line, '')

    def test_click_from_the_browser(self):
        camera = CameraCrosshair()
        seen = []
        camera.param.watch(lambda event: seen.append(camera.clicked_position), 'clicked')
        camera.clicked = json.dumps({'x': 100.5, 'y': 20.0, 'n': 1})     # what the browser sends
        camera.clicked = json.dumps({'x': 100.5, 'y': 20.0, 'n': 2})     # same spot again is a new click
        self.assertEqual(seen, [(100.5, 20.0), (100.5, 20.0)])

    def test_menu_choice_from_the_browser(self):
        camera = CameraCrosshair(actions=['Move Here', 'Grip Object'])
        self.assertIsNone(camera.chosen_action)
        seen = []
        camera.param.watch(lambda event: seen.append(camera.chosen_action), 'chosen')
        for n in (1, 2):                       # twice the same choice at the same spot is two events
            camera.chosen = json.dumps({'action': 'Grip Object', 'x': 12.5, 'y': 30.0, 'n': n})
        self.assertEqual(seen, [('Grip Object', (12.5, 30.0))] * 2)

    def test_items_are_up_to_the_user(self):
        one, other = CameraCrosshair(actions=['A']), CameraCrosshair(actions=['B', 'C'])
        self.assertEqual((one.actions, other.actions), (['A'], ['B', 'C']))
        one.actions = ['X', 'Y', 'Z']                 # can be changed at any time
        self.assertEqual((one.actions, other.actions), (['X', 'Y', 'Z'], ['B', 'C']))
        from jetauto_panel.panels.camera_crosshair import demo
        self.assertEqual(demo('http://localhost/x.jpg', ['Look', 'Photo'])[0].actions, ['Look', 'Photo'])
        self.assertEqual(demo('http://localhost/x.jpg')[0].actions, ['Look Here', 'Move Here', 'Grip Object'])

    def test_no_menu_without_actions(self):
        self.assertEqual(CameraCrosshair().actions, [])
        with self.assertRaises((TypeError, ValueError)):
            CameraCrosshair(actions=[1, 2])

    def test_default_size(self):
        camera = CameraCrosshair()
        self.assertEqual((camera.width, camera.image_width, camera.image_height), (640, 640, 400))
        self.assertIsNone(CameraCrosshair(sizing_mode="stretch_width").width)


if __name__ == '__main__':
    unittest.main()
