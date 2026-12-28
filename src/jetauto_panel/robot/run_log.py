"""What the panel's programs say and how fast the panel answers, in a file (logs/panel.log), to look at after something went
wrong.

    log = RunLog(port, own=('servo_widget', ...))     # a node, for the executor
    log.start(); ...; log.close()

The file never needs more than FILES x SIZE on the disk: the oldest part is deleted. With less than RESERVE free nothing is
written at all. Messages of the panel's own nodes are kept, of all others only warnings and errors.
"""
import http.client
import logging
import logging.handlers
import re
import shutil
import threading
import time

import numpy as np
from rcl_interfaces.msg import Log
from rclpy.node import Node

from jetauto_panel.paths import ROOT

FILE = ROOT / 'logs' / 'panel.log'
SIZE, FILES = 2_000_000, 5         # bytes of one file, and how many: 10 MB in all
RESERVE = 1_000_000_000            # bytes that must stay free on the disk
LONGEST = 600                      # characters of one message
WARNING = 30                       # rcl_interfaces/Log.WARN


class Quiet(logging.handlers.RotatingFileHandler):
    def handleError(self, record):
        """A full disk must not disturb the panel."""


class LogFile:
    CHECK = 30.0             # s between two looks at the free space
    MOST = 100               # lines in PERIOD, more are only counted
    SAME = 3                 # times the same text (but for its numbers) in PERIOD
    PERIOD = 10.0            # s

    def __init__(self, path=FILE, size=SIZE, files=FILES, reserve=RESERVE, free=lambda path: shutil.disk_usage(path).free):
        self.reserve, self.free, self.folder = reserve, free, path.parent
        self.lock = threading.Lock()
        self.handler, self.room, self.checked = None, False, -self.CHECK
        self.begin, self.lines, self.left_out, self.texts = 0.0, 0, 0, {}
        try:
            self.folder.mkdir(parents=True, exist_ok=True)
            self.handler = Quiet(path, maxBytes=size, backupCount=files - 1, encoding='utf-8', delay=True)
            self.handler.setFormatter(logging.Formatter('%(asctime)s.%(msecs)03d %(message)s', '%Y-%m-%d %H:%M:%S'))
        except OSError:
            pass                                       # then without

    def write(self, text):
        now = time.monotonic()
        with self.lock:
            if now - self.begin > self.PERIOD:
                left_out, self.begin, self.lines, self.left_out, self.texts = self.left_out, now, 0, 0, {}
                if left_out:
                    self._write(f'({left_out} more messages left out)')
            same = re.sub(r'\d+', '#', text[:200])
            self.texts[same] = self.texts.get(same, 0) + 1
            if self.lines >= self.MOST or self.texts[same] > self.SAME:
                self.left_out += 1
                return
            self.lines += 1
            self._write(text)

    def _write(self, text):
        now = time.monotonic()
        if now - self.checked >= self.CHECK:
            self.checked = now
            try:
                self.room = self.free(self.folder) > self.reserve
            except OSError:
                self.room = False
        if self.handler is None or not self.room:
            return
        text = text if len(text) <= LONGEST else text[:LONGEST] + ' ...'
        self.handler.handle(logging.LogRecord('panel', logging.INFO, '', 0, text.replace('\n', ' | '), None, None))

    def close(self):
        if self.handler is not None:
            self.handler.close()


class RunLog(Node):
    EVERY = 1.0              # s between two questions to the panel
    SUMMARY = 60.0           # s
    SLOW = 0.5               # s: such an answer gets a line of its own

    def __init__(self, port, own, file=None):
        super().__init__('run_log')
        self.port, self.own, self.file = port, set(own), file or LogFile()
        self.closed = threading.Event()
        self.thread = threading.Thread(target=self.watch, daemon=True)
        self.create_subscription(Log, '/rosout', self.on_message, 200)

    def start(self):
        self.file.write('---- The panel starts')
        self.thread.start()
        return self

    def on_message(self, msg):
        if msg.level >= WARNING or msg.name in self.own:
            level = {30: 'WARN ', 40: 'ERROR ', 50: 'FATAL '}.get(msg.level, '')
            self.file.write(f'{level}{msg.name}: {msg.msg}')

    def ask(self):
        """Seconds until the panel's web server answers: what a click on the page waits for, too."""
        begin = time.monotonic()
        connection = http.client.HTTPConnection('localhost', self.port, timeout=20)
        try:
            connection.request('HEAD', '/static/js/bokeh.min.js')
            connection.getresponse().read()
        finally:
            connection.close()
        return time.monotonic() - begin

    def watch(self):
        took, since, cpu = [], time.monotonic(), time.process_time()
        while not self.closed.wait(self.EVERY):
            try:
                took.append(self.ask())
                if took[-1] > self.SLOW:
                    self.file.write(f'The panel answered after {took[-1]:.1f} s')
            except OSError as e:
                self.file.write(f'The panel did not answer: {e or type(e).__name__}')
            now = time.monotonic()
            if took and now - since >= self.SUMMARY:
                used = time.process_time()
                median, most = np.percentile(took, (50, 95)) * 1000
                self.file.write(f'Answers of the panel: median {median:.0f} ms, 95 % within {most:.0f} ms, longest '
                                f'{max(took) * 1000:.0f} ms, processor {100 * (used - cpu) / (now - since):.0f} % of a core')
                took, since, cpu = [], now, used

    def close(self):
        self.closed.set()
        self.file.write('---- The panel ends')
        self.file.close()
