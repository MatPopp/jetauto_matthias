"""The direct line of the keyboard control: the real web server on this computer, and the browser's part in node. No ROS runs."""
import asyncio
import json
import shutil
import subprocess
import types
import unittest

import panel as pn
from tornado.websocket import websocket_connect

from jetauto_panel.drive.keyboard_socket import PATH, keyboard_route
from jetauto_panel.panels.keyboard_control.keyboard_control import KeyboardControl

PORT = 22391


class Server(unittest.TestCase):
    def test_reports_arrive_and_are_answered(self):
        got = []

        server = pn.serve({'/': lambda: pn.pane.Str('page')}, threaded=True, port=PORT, show=False,
                          extra_patterns=[keyboard_route(types.SimpleNamespace(report=lambda d: got.append(d) or d.get('keys')))])
        self.addCleanup(server.stop)

        async def talk():
            for _ in range(50):
                try:
                    line = await websocket_connect(f'ws://localhost:{PORT}/{PATH}')
                    break
                except OSError:
                    await asyncio.sleep(0.1)
            answers = []
            for text in (json.dumps({'run': 'a', 'keys': ['KeyW']}), 'not json', '[1]', json.dumps({'run': 'a', 'end': True})):
                await line.write_message(text)
                answers.append(await asyncio.wait_for(line.read_message(), 2))
            line.close()
            return answers
        self.assertEqual(asyncio.run(talk()), ['ok'] * 4)
        self.assertEqual([d for d in got if isinstance(d, dict)], [{'run': 'a', 'keys': ['KeyW']}, {'run': 'a', 'end': True}])


@unittest.skipIf(shutil.which('node') is None, 'node is not installed')
class Browser(unittest.TestCase):
    def test_a_slow_robot_gets_only_new_reports(self):
        """60 reports a second for 1 s, each answered after 200 ms."""
        script = KeyboardControl._esm + """
        const got = []
        class Slow {
          readyState = 0
          constructor() { setTimeout(() => { this.readyState = 1; this.onopen() }, 50) }
          send(text) { got.push({ at: performance.now(), made: JSON.parse(text).made, end: JSON.parse(text).end }); setTimeout(() => this.onmessage(), 200) }
          close() {}
        }
        const line = reporter(() => new Slow())
        const timer = setInterval(() => line.send(JSON.stringify({ made: performance.now() })), 16)
        setTimeout(() => { clearInterval(timer); line.send(JSON.stringify({ made: performance.now(), end: true })) }, 1000)
        setTimeout(() => console.log(JSON.stringify(got)), 1600)
        """
        done = subprocess.run(['node', '--input-type=module'], input=script, capture_output=True, text=True, timeout=20)
        self.assertEqual(done.returncode, 0, done.stderr)
        got = json.loads(done.stdout)
        self.assertLess(len(got), 9)
        self.assertGreater(len(got), 3)
        self.assertLess(max(r['at'] - r['made'] for r in got), 215)           # never older than one answer
        self.assertTrue(got[-1]['end'], 'the last one arrives')

    def test_a_lost_line_is_made_again_without_old_reports(self):
        script = KeyboardControl._esm + """
        const got = [], lines = []
        const line = reporter(() => { const s = { readyState: 1, send: (t) => got.push(t) }; lines.push(s); return s })
        line.send("1"); line.send("2")                  // 2 waits for the answer
        lines[0].readyState = 3; lines[0].onclose()
        line.send("3")
        console.log(JSON.stringify([got, lines.length]))
        """
        done = subprocess.run(['node', '--input-type=module'], input=script, capture_output=True, text=True, timeout=20)
        self.assertEqual(json.loads(done.stdout or 'null'), [['1', '3'], 2], done.stderr)


if __name__ == '__main__':
    unittest.main()
