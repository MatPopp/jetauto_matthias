"""The panel's side of the search mode: runs the search process while "Search" is on and tells it what is in the map.

The drawings in the map (AnnotationStore) are the master copy. The search process gets them when it starts and whenever
they become those of another map ("New map", "Open", "Redraw map"). Every such copy has a token which its answers carry:
answers to an older copy are places in another map and are dropped. No ROS in here, see SearchLink for that.
"""
import json
import os
import signal
import subprocess
import tempfile
import threading
import time
import uuid

from jetauto_panel.navigation.map_files import Refused
from jetauto_panel.paths import ROOT

SOURCE = 'search'                # of its markers in the map
PYTHON = '/usr/bin/python3'      # torch is there, not in the panel's .venv
LOG = os.path.join(tempfile.gettempdir(), 'jetauto_search.log')
DRIFT = 'No mapping runs: the places drift while the robot drives.'


class SearchControl:
    END_TIME = 8.0               # s until a search that does not end is killed

    def __init__(self, store, popen=subprocess.Popen, clock=time.monotonic, log=LOG):
        self.store, self.popen, self.clock, self.log = store, popen, clock, log
        self.send = lambda text: None        # sends to the search process, see SearchLink
        self.lock = threading.RLock()
        self.on = False
        self.process, self.ending = None, None          # ending: when it was asked to end
        self.sent, self.token = None, None
        self.state, self.problem, self.frame, self.note = '', '', None, ''

    def start(self):
        with self.lock:
            self.on, self.note, self.state, self.problem, self.sent = True, '', 'starting ...', '', None
        self.check()

    def stop(self, why=''):
        """Returns at once, what was found stays in the map."""
        with self.lock:
            self.on, self.note, self.token = False, why, None
        self.check()

    def close(self):
        """Ends the process and waits for it."""
        self.stop()
        while self.process is not None:
            time.sleep(0.05)
            self.check()

    def check(self):
        """Regularly: starts, ends and informs the process as needed."""
        with self.lock:
            if self.process is not None and self.process.poll() is not None:
                if self.on and self.ending is None:
                    self.on, self.note = False, f'The search has ended by itself, see {self.log}'
                self.process, self.ending = None, None
            if self.on and self.process is None:
                # One thread for numpy: several cost seven times the processor time and are not faster (search/floor.py)
                one_thread = dict(OPENBLAS_NUM_THREADS='1', OMP_NUM_THREADS='1')
                paths = [str(ROOT / 'src'), os.environ.get('PYTHONPATH', '')]
                with open(self.log, 'w') as log:
                    self.process = self.popen(
                        [PYTHON, '-m', 'jetauto_panel.search.search_node', '--on', '--parent', str(os.getpid())],
                        stdout=log, stderr=subprocess.STDOUT, start_new_session=True,    # not ended by Ctrl+C here
                        env=dict(os.environ, **one_thread, PYTHONPATH=os.pathsep.join(filter(None, paths))))
            elif not self.on and self.process is not None and self.ending is None:
                self.ending = self.clock()
                self.process.send_signal(signal.SIGINT)
            elif self.ending is not None and self.clock() - self.ending > self.END_TIME:
                self.process.kill()              # also if it was switched on again: the next one starts then
            if self.on:
                self.inform()

    def inform(self):
        with self.store.lock:
            now = self.store.replaced, self.store.hidden
            if now == self.sent:
                return
            markers = [m for m in [*self.store.markers.values(), *self.store.deleted.values()] if m.source == SOURCE]
            keys = [int(m.key) for m in markers] + [int(key) for source, key in self.store.ignored if source == SOURCE]
            drawn = self.store.markers or self.store.poses or self.store.areas
            frame = self.store.map_info['frame'] if drawn else None
        self.sent, self.token = now, uuid.uuid4().hex
        self.send(json.dumps(dict(
            token=self.token, wait=now[1], frame=frame, next_id=max(keys, default=0) + 1,
            objects=[dict(id=m.key, kind=m.kind, x=m.x, y=m.y, outline=m.outline, height=m.height, size=m.size)
                     for m in markers if m.outline and len(m.size) == 2])))

    def take(self, text, frame):
        """A message with detections for the map. Those of others pass, see AnnotationStore.apply_message()."""
        try:
            data = json.loads(text)
            mine = data.get('source') == SOURCE
        except (ValueError, AttributeError):
            mine = False
        if not mine:
            self.store.apply_message(text, frame)
            return
        with self.lock, self.store.lock:
            if data.get('token') != self.token or self.token is None or \
                    self.sent != (self.store.replaced, self.store.hidden) or self.store.hidden:
                return
            try:
                self.store.apply_message(text, frame)
                self.problem, self.frame = '', frame
            except Refused as e:
                self.problem = str(e)
                raise

    def count(self):
        with self.store.lock:
            kinds = [m.kind for m in self.store.markers.values() if m.source == SOURCE]
        return kinds.count('object'), kinds.count('container')

    def deleted(self):
        """Number of things that are not shown because they, or what lay in their place before, were deleted by hand."""
        with self.store.lock:
            return 0 if self.store.hidden else sum(source == SOURCE for source, key in self.store.deleted)

    def show_deleted(self):
        self.store.restore_deleted(SOURCE)

    def text(self):
        objects, containers = self.count()
        lines = [f'{objects} object{"" if objects == 1 else "s"}, {containers} container{"" if containers == 1 else "s"}']
        if self.on:
            lines.append(self.problem or self.state)
            if self.frame == 'odom' and not self.problem:
                lines.append(DRIFT)
        elif self.process is not None:
            lines.append('ending ...')
        elif self.note:
            lines.append(self.note)
        return '\n'.join(lines)
