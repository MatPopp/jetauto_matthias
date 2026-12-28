"""The log of the panel (robot/run_log.py): what it writes, and that it never needs more than its share of the disk."""
import http.server
import tempfile
import threading
import types
import unittest
from pathlib import Path

try:
    from jetauto_panel.robot import run_log
except ImportError:
    run_log = None


@unittest.skipIf(run_log is None, 'ROS 2 is not sourced')
class File(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.path = Path(folder.name) / 'logs' / 'panel.log'

    def file(self, **kwargs):
        log = run_log.LogFile(self.path, **kwargs)
        self.addCleanup(log.close)
        return log

    def text(self):
        return self.path.read_text() if self.path.exists() else ''

    def test_never_larger_than_allowed(self):
        log = self.file(size=5000, files=3)
        log.MOST = log.SAME = 10 ** 9
        for i in range(2000):
            log.write(f'message {i} ' + 'x' * 100)
        sizes = [p.stat().st_size for p in self.path.parent.iterdir()]
        self.assertEqual(len(sizes), 3)
        self.assertLessEqual(max(sizes), 5000)
        self.assertIn('message 1999', self.text())
        self.assertLessEqual(run_log.SIZE * run_log.FILES, 10_000_000)

    def test_nothing_on_a_full_disk(self):
        log = self.file(free=lambda path: 10 ** 8)
        log.write('hello')
        self.assertEqual(self.text(), '')

    def test_goes_on_when_there_is_room_again(self):
        free = [0]
        log = self.file(free=lambda path: free[0])
        log.write('one')
        free[0], log.checked = 10 ** 10, -1e9
        log.write('two')
        self.assertNotIn('one', self.text())
        self.assertIn('two', self.text())

    def test_floods_and_long_messages(self):
        log = self.file()
        for i in range(1000):
            log.write(f'sensor {i} is late')
        log.write('y' * 10000)
        self.assertEqual(self.text().count('late'), log.SAME)
        self.assertLess(len(self.text()), 1500)
        log.begin = -1e9
        log.write('later')
        self.assertIn('997 more messages left out', self.text())

    def test_a_folder_that_cannot_be_made(self):
        self.path.parent.write_text('a file')
        self.file().write('hello')

    def test_which_messages(self):
        written = []
        node = types.SimpleNamespace(own={'servo_widget'}, file=types.SimpleNamespace(write=written.append))
        for name, level in (('servo_widget', 20), ('controller_server', 20), ('controller_server', 40)):
            run_log.RunLog.on_message(node, types.SimpleNamespace(name=name, level=level, msg='text'))
        self.assertEqual(written, ['servo_widget: text', 'ERROR controller_server: text'])

    def test_response_time(self):
        class Answer(http.server.BaseHTTPRequestHandler):
            def do_HEAD(self):
                self.send_response(200)
                self.end_headers()

            def log_message(self, *args):
                pass
        server = http.server.HTTPServer(('localhost', 0), Answer)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        self.assertLess(run_log.RunLog.ask(types.SimpleNamespace(port=server.server_port)), 1.0)


if __name__ == '__main__':
    unittest.main()
