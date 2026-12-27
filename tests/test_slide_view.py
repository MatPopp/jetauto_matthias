"""The layout of previews and views (panels/slide_view.py) and what it needs from the widgets. No browser, no robot."""
import unittest

import panel as pn

from jetauto_panel.panels.camera_crosshair import CameraCrosshair
from jetauto_panel.panels.slide_view import SlideView, demo

try:
    from jetauto_panel.navigation.map_widget import MapWidget
except ImportError:
    MapWidget = None


class Layout(unittest.TestCase):
    def test_parts_can_be_given_after_making_it(self):
        slides = SlideView(titles=['a', 'b'])
        seen = []
        slides.param.watch(lambda event: seen.append(event.new), 'selected')
        slides.views = [pn.pane.Str('A'), pn.pane.Str('B')]
        slides.previews = [pn.pane.Str('a'), pn.pane.Str('b')]
        slides.selected = 1
        self.assertEqual(seen, [1])
        self.assertIsNotNone(slides.get_root())

    def test_side_bar_and_closing(self):
        slides = SlideView(side=[pn.pane.Str('controls')])
        self.assertTrue(slides.strip_open and slides.side_open)
        slides.param.update(strip_open=False, side_open=False)
        self.assertIsNotNone(slides.get_root())

    def test_demo(self):
        slides = demo()
        self.assertEqual(len(slides.previews), len(slides.titles))
        self.assertEqual(len(slides.views), len(slides.titles))

    def test_a_camera_pane_streams_always_unless_asked(self):
        self.assertFalse(CameraCrosshair(src='x').pause_hidden)


class NoSource:
    def __init__(self):
        self.asked = 0

    def map_image(self):
        self.asked += 1
        return 0, None

    def frame(self):
        return 'odom'

    def robot(self, frame):
        return None

    def scan_in(self, frame):
        return None


@unittest.skipIf(MapWidget is None, 'ROS 2 is not sourced')
class Map(unittest.TestCase):
    def test_hidden_map_is_not_updated(self):
        source, shown = NoSource(), [False]
        widget = MapWidget(source, shown=lambda: shown[0])
        self.assertEqual(source.asked, 0)
        shown[0] = True
        widget.update()
        self.assertEqual(source.asked, 1)

    def test_preview_is_only_the_map(self):
        widget = MapWidget(NoSource(), width=230, height=170, preview=True)
        self.assertEqual(len(widget.panel()), 1)
        self.assertIsNone(widget.plot.toolbar_location)


if __name__ == '__main__':
    unittest.main()
