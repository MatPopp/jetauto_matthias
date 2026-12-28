"""The panel's side of the search mode: its process, and which finds get into the map. No ROS, no process runs."""
import json
import signal
import unittest

from jetauto_panel.navigation.annotations import AnnotationStore
from jetauto_panel.navigation.map_files import Refused
from jetauto_panel.search.search_widget import SearchWidget
from jetauto_panel.search.search_control import DRIFT, SearchControl


class Process:
    def __init__(self, *args, **kwargs):
        self.code, self.got = None, []

    def poll(self):
        return self.code

    def send_signal(self, number):
        self.got.append(number)

    def kill(self):
        self.code = -9


class Control(unittest.TestCase):
    def setUp(self):
        self.now, self.sent, self.started = 0.0, [], []
        self.store = AnnotationStore()
        self.control = SearchControl(self.store, popen=self.popen, clock=lambda: self.now, log='/dev/null')
        self.control.send = lambda text: self.sent.append(json.loads(text))

    def popen(self, *args, **kwargs):
        self.started.append(Process())
        self.env = kwargs['env']
        return self.started[-1]

    def finds(self, *ids, token=None, frame='map', shown='map'):
        items = [dict(id=i, kind='object', x=i, y=0, height=0.03, size=[0.1, 0.1],
                      outline=[[i, 0], [i + 0.1, 0], [i, 0.1]]) for i in ids]
        self.control.take(json.dumps(dict(source='search', frame=frame, objects=items,
                                          token=token or self.sent[-1]['token'])), shown)

    def keys(self):
        return sorted(m.key for m in self.store.markers.values() if m.source == 'search')

    def test_on_and_off(self):
        self.control.start()
        self.control.check()
        self.assertEqual((len(self.started), len(self.sent)), (1, 1))
        self.assertEqual(self.env['OPENBLAS_NUM_THREADS'], '1')
        self.finds(1, 2)
        self.assertIn('2 objects, 0 containers', self.control.text())
        self.control.stop()
        self.assertEqual(self.started[0].got, [signal.SIGINT])
        self.finds(1)                                  # sent before it ended: too late
        self.assertEqual(self.keys(), ['1', '2'])
        self.started[0].code = 0
        self.control.start()
        self.assertEqual(len(self.started), 2)
        self.assertEqual([o['id'] for o in self.sent[-1]['objects']], ['1', '2'])      # it goes on with them
        self.assertEqual((self.sent[-1]['frame'], self.sent[-1]['next_id']), ('map', 3))

    def test_on_again_while_it_ends(self):
        self.control.start()
        self.control.stop()
        self.control.start()
        self.assertEqual(len(self.started), 1)
        self.now = 9.0                                 # it hangs
        self.control.check()
        self.control.check()
        self.assertEqual((self.started[0].code, len(self.started), self.control.on), (-9, 2, True))

    def test_ended_by_itself(self):
        self.control.start()
        self.started[0].code = 1
        self.control.check()
        self.assertFalse(self.control.on)
        self.assertIn('ended by itself', self.control.text())
        self.assertEqual(len(self.started), 1)

    def test_new_map(self):
        self.control.start()
        self.finds(1)
        old = self.sent[-1]['token']
        self.store.new_mapping()
        self.finds(1, token=old)                       # a place in the old map
        self.assertEqual(self.keys(), [])
        self.control.check()
        self.assertEqual((self.sent[-1]['objects'], self.sent[-1]['frame']), ([], None))
        self.finds(1, token=old)
        self.assertEqual(self.keys(), [])
        self.finds(1)
        self.assertEqual(self.keys(), ['1'])

    def test_waits_while_the_map_is_not_there(self):
        self.control.start()
        self.finds(1)
        self.store.hide(True)
        self.finds()                                   # must not empty the map that is being loaded
        self.control.check()
        self.assertTrue(self.sent[-1]['wait'])
        self.finds()
        self.store.hide(False)
        self.control.check()
        self.assertFalse(self.sent[-1]['wait'])
        self.assertEqual([o['id'] for o in self.sent[-1]['objects']], ['1'])

    def test_deleted_by_hand_stays_deleted(self):
        self.control.start()
        self.finds(1, 2)
        self.store.delete_marker(next(m.id for m in self.store.markers.values() if m.key == '2'))
        self.control.stop()
        self.started[0].code = 0
        self.control.start()
        self.assertEqual([o['id'] for o in self.sent[-1]['objects']], ['1', '2'])      # known, so not found anew
        self.finds(1, 2)
        self.assertEqual(self.keys(), ['1'])
        self.finds(1)                                  # taken away
        self.assertEqual((self.store.deleted, self.sent[-1]['next_id']), ({}, 3))

    def test_deleted_ones_are_shown_again(self):
        self.control.start()
        self.finds(1, 2)
        widget = SearchWidget(self.control)
        self.assertFalse(widget.deleted.visible)
        self.store.delete_marker(next(m.id for m in self.store.markers.values() if m.key == '2'))
        self.finds(1, 2)
        widget.update()
        self.assertTrue(widget.deleted.visible and ' 1 ' in widget.deleted.name)
        widget.show_deleted()
        self.assertEqual((self.keys(), widget.deleted.visible), (['1', '2'], False))
        self.finds(1, 2)
        self.assertEqual((self.keys(), self.store.ignored), (['1', '2'], set()))
        self.assertEqual(len({m.id for m in self.store.markers.values()}), 2)

    def test_taken_away_by_the_robot(self):
        self.control.start()
        self.finds(1, 2)
        old = self.sent[-1]['token']
        self.store.forget_marker(next(m.id for m in self.store.markers.values() if m.key == '2'))
        self.finds(1, 2, token=old)                    # does not come back
        self.control.check()
        self.assertEqual([o['id'] for o in self.sent[-1]['objects']], ['1'])
        self.assertEqual((self.keys(), self.store.ignored), (['1'], set()))

    def test_texts(self):
        self.control.start()
        self.finds(1, frame='odom', shown='odom')
        self.assertIn(DRIFT, self.control.text())
        with self.assertRaises(Refused):
            self.finds(1, frame='odom', shown=None)
        self.assertIn('mapping has ended', self.control.text())

    def test_other_detectors_pass(self):
        self.control.take('{"source": "cam", "frame": "map", "objects": [{"id": 1, "kind": "object", "x": 1, "y": 2}]}', 'map')
        self.assertEqual(len(self.store.markers), 1)
        with self.assertRaises(Refused):
            self.control.take('nonsense', 'map')


if __name__ == '__main__':
    unittest.main()
