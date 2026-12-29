"""Starts the lidar driver again when it has lost the lidar.

On 2026-12-29 the USB hub dropped out for a moment. The lidar came back under another name, but the driver kept the old one open and
sent nothing any more, without an error. The robot does not drive without the lidar.
"""
import os
import signal
import subprocess
import threading
import time

DEVICE = '/dev/lidar'                              # always points to the lidar, whatever its number is
DRIVER = '/sclidar'                                # end of the program's path
LOG = '/tmp/jetauto_lidar.log'


def drivers():
    """[(pid, command line, environment)] of the running drivers."""
    found = []
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            with open(f'/proc/{pid}/cmdline', 'rb') as f:
                command = f.read().decode(errors='replace').split('\0')[:-1]
            if command and command[0].endswith(DRIVER):
                with open(f'/proc/{pid}/environ', 'rb') as f:
                    environment = dict(e.split('=', 1) for e in f.read().decode(errors='replace').split('\0') if '=' in e)
                found.append((int(pid), command, environment))
        except OSError:                            # it has ended meanwhile, or belongs to somebody else
            pass
    return found


def start(command, environment):
    with open(LOG, 'ab') as log:                   # it stays when the panel ends, as the one of the bringup
        return subprocess.Popen(command, env=environment, stdout=log, stderr=log, start_new_session=True)


class LidarWatch:
    PERIOD = 0.5           # s
    PATIENCE = 5.0         # s without data until the driver is started again
    AGAIN = 20.0           # s until the next try
    TRIES = 3              # in a row
    ENDS = 3.0             # s the old driver has for ending

    def __init__(self, has_data, on_change, drivers=drivers, start=start, there=lambda: os.path.exists(DEVICE)):
        """has_data(): is there a current scan? on_change(text): what to show, '' if the lidar works."""
        self.has_data, self.on_change = has_data, on_change
        self.drivers, self.start_driver, self.there = drivers, start, there
        self.last, self.tried, self.tries = None, -1e9, 0              # last: when there were data. None: never yet
        self.known, self.child, self.text = None, None, ''
        self._stop_event = threading.Event()

    def start(self):
        threading.Thread(target=self._run, daemon=True).start()
        return self

    def stop(self):
        self._stop_event.set()

    def _run(self):
        while not self._stop_event.wait(self.PERIOD):
            try:
                text = self.look(time.monotonic())
            except Exception as e:                 # the watch goes on
                text = f'The lidar driver could not be started again: {e}'
            if text != self.text:
                self.text = text
                self.on_change(text)

    def look(self, now):
        if self.has_data():
            if self.last is None or now - self.last > 1.0 or self.known is None:
                self.known = next(iter(self.drivers()), self.known)            # as it was started
            self.last, self.tries = now, 0
            return ''
        if self.last is None or now - self.last < self.PATIENCE:
            return self.text
        if not self.there():
            return 'The lidar is not connected: look at its cable and at the USB hub'
        if self.tries >= self.TRIES:
            return 'The lidar sends no data, starting its driver again did not help'
        if now - self.tried >= self.AGAIN:
            self.tried, self.tries = now, self.tries + 1
            self.restart()
        return 'The lidar sent no data, its driver was started again'

    def restart(self):
        running = self.drivers()
        self.known = running[0] if running else self.known
        if self.known is None:
            raise RuntimeError('it is not known how')
        for pid, *_ in running:
            self.end(pid)
        self.child = self.start_driver(*self.known[1:])

    def end(self, pid):
        for number in (signal.SIGINT, signal.SIGKILL):
            try:
                os.kill(pid, number)
            except ProcessLookupError:
                return
            until = time.monotonic() + self.ENDS
            while time.monotonic() < until:
                if self.child is not None:
                    self.child.poll()              # else its own one stays as a zombie
                if pid not in [d[0] for d in self.drivers()]:
                    return
                time.sleep(0.1)
