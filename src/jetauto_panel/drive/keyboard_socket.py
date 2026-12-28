"""The direct line from the browser's keyboard control to KeyboardMode: a WebSocket of the panel's web server.

    pn.serve(..., extra_patterns=[keyboard_route(mode)])

As a property of the page, each report waited for everything else the page does. On a busy panel they came faster than they
were read: the robot repeated old movements, up to a minute late, and as reports kept coming nothing noticed. Here each one is
answered, and the browser sends the next only after the answer (panels/keyboard_control): none is ever waiting behind another.
"""
import json

from tornado.websocket import WebSocketHandler

PATH = 'keyboard'


class KeyboardSocket(WebSocketHandler):
    def initialize(self, mode):
        self.mode = mode

    def open(self):
        self.set_nodelay(True)

    def on_message(self, message):
        try:
            self.mode.report(json.loads(message))
        except (ValueError, TypeError, AttributeError):
            pass
        self.write_message('ok')


def keyboard_route(mode):
    return '/' + PATH, KeyboardSocket, dict(mode=mode)
