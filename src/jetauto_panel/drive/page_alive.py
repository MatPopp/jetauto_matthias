"""Is a page of the panel open somewhere? "Tidy area" only drives while there is one: without it nobody could press STOP.

    alive = PageAlive()
    pn.serve(..., extra_patterns=[alive_route(alive)])          # and PageLine(path=PATH) on the page
    alive.problem()                                             # '' if there is one

The panel asks each page once a second ("ping" of the WebSocket). The browser answers by itself, also in a hidden tab, where
timers of the page hardly run.
"""
import time

import panel as pn
import param
from panel.custom import JSComponent
from tornado.ioloop import PeriodicCallback
from tornado.websocket import WebSocketClosedError, WebSocketHandler

pn.extension()

PATH = 'page_alive'
ASK = 1000              # ms between two questions


class PageAlive:
    GONE = 3.0          # s without an answer
    BACK = 3.0          # s with answers until it counts as back

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.last, self.since = float('-inf'), float('inf')

    def answered(self):
        now = self.clock()
        if now - self.last > self.GONE:
            self.since = now
        self.last = now

    def problem(self):
        now = self.clock()
        if now - self.last > self.GONE:
            return 'no page of the panel is open or answers, nobody could stop the robot'
        return '' if now - self.since >= self.BACK else 'the page is just back'


class AliveSocket(WebSocketHandler):
    def initialize(self, alive):
        self.alive, self.timer = alive, PeriodicCallback(self.ask, ASK)

    def open(self):
        self.set_nodelay(True)
        self.alive.answered()
        self.timer.start()

    def ask(self):
        try:
            self.ping(b'?')
        except WebSocketClosedError:
            self.timer.stop()

    def on_pong(self, data):
        self.alive.answered()

    def on_message(self, message):
        pass

    def on_close(self):
        self.timer.stop()


def alive_route(alive):
    return '/' + PATH, AliveSocket, dict(alive=alive)


class PageLine(JSComponent):
    """Nothing to see, keeps the connection."""
    path = param.String(default=PATH)

    _esm = """
    export function keep(create, later) {
      let line = null, over = false
      const connect = () => {
        if (over) return
        line = create()
        line.onclose = () => later(connect, 1000)
      }
      connect()
      return () => { over = true; line.close() }
    }

    export function render({ model }) {
      const url = new URL(model.path, document.baseURI)
      url.protocol = url.protocol === "https:" ? "wss:" : "ws:"
      model.on("remove", keep(() => new WebSocket(url), setTimeout))
      return document.createElement("div")
    }
    """
