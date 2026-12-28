"""The page's sign of life: the real web server on this computer, and the browser's part in node. No ROS runs."""
import asyncio
import json
import shutil
import subprocess
import time
import unittest

import panel as pn
from tornado.websocket import websocket_connect

from jetauto_panel.drive.page_alive import PATH, PageAlive, PageLine, alive_route

PORT = 22392


class Times(unittest.TestCase):
    def test_gone_and_back(self):
        now = [100.0]
        alive = PageAlive(lambda: now[0])
        self.assertIn('no page', alive.problem())
        def answers(seconds):
            for _ in range(seconds):
                alive.answered()
                now[0] += 1.0
        answers(2)
        self.assertIn('just back', alive.problem())
        answers(2)
        self.assertEqual(alive.problem(), '')
        now[0] += 2.5
        self.assertIn('no page', alive.problem())
        answers(4)
        self.assertEqual(alive.problem(), '')


class Server(unittest.TestCase):
    def test_a_page_that_does_nothing_but_be_open(self):
        alive = PageAlive()
        server = pn.serve({'/': lambda: pn.pane.Str('page')}, threaded=True, port=PORT, show=False, extra_patterns=[alive_route(alive)])
        self.addCleanup(server.stop)

        async def talk():
            for _ in range(50):
                try:
                    line = await websocket_connect(f'ws://localhost:{PORT}/{PATH}')
                    break
                except OSError:
                    await asyncio.sleep(0.1)
            await asyncio.sleep(3.6)
            while_open = alive.problem()
            line.close()
            await asyncio.sleep(3.6)
            return while_open, alive.problem()
        while_open, after = asyncio.run(talk())
        self.assertEqual(while_open, '')
        self.assertIn('no page', after)


@unittest.skipIf(shutil.which('node') is None, 'node is not installed')
class Browser(unittest.TestCase):
    def test_connects_again_until_the_page_is_closed(self):
        script = PageLine._esm + """
        const lines = [], waiting = []
        const end = keep(() => { const l = { close() { this.closed = true } }; lines.push(l); return l }, (f) => waiting.push(f))
        lines[0].onclose(); waiting.shift()()            // lost: a second later again
        end()
        lines[1].onclose(); waiting.shift()()            // now it is over
        console.log(JSON.stringify([lines.length, lines[1].closed]))
        """
        done = subprocess.run(['node', '--input-type=module'], input=script, capture_output=True, text=True, timeout=20)
        self.assertEqual(json.loads(done.stdout or 'null'), [2, True], done.stderr)


if __name__ == '__main__':
    unittest.main()
