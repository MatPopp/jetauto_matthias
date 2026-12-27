"""Starts and stops the mapping programs: slam_toolbox for 2D, RTAB-Map for 3D. One at a time.

Both send `/map` and the transform map -> odom, two of them would fight each other. Only the vendor's inner launch files
are used: the outer ones (slam.launch.py ...) start the motor, camera and lidar drivers a second time.

The arm and the grip suggestions belong to the panel, they are handed in as functions.
"""
import os
import re
import signal
import subprocess
import tempfile
import threading
import time
from pathlib import Path

from jetauto_panel.navigation.map_files import Refused
from jetauto_panel.navigation.map_source import MAP

IDLE, STARTING, RUNNING, STOPPING = 'idle', 'starting', 'running', 'stopping'
LAUNCH_FILES = {'2D': 'slam_base.launch.py', '3D': 'rtabmap.launch.py'}
LAUNCH_FOLDER = Path.home() / 'ros2_ws/src/slam/launch/include'
LOG = os.path.join(tempfile.gettempdir(), 'jetauto_mapping.log')
PROGRAMS = {'sync_slam_toolbox_node', 'async_slam_toolbox_node', 'localization_slam_toolbox_node',
            'lifelong_slam_toolbox_node', 'map_and_localization_slam_toolbox_node', 'rtabmap', 'cartographer_node',
            'slam_gmapping', 'amcl'}


def running_programs():
    """Names of the mapping programs that run on this computer, whoever started them."""
    found = set()
    for path in Path('/proc').glob('[0-9]*/cmdline'):
        try:
            name = os.path.basename(path.read_bytes().split(b'\0')[0].decode(errors='replace'))
        except OSError:
            continue                    # it has ended meanwhile
        if name in PROGRAMS:
            found.add(name)
    return sorted(found)


def short(path):
    """The path as it is shown, ~ for the home folder."""
    text, home = str(path), str(Path.home())
    return '~' + text[len(home):] if text.startswith(home + os.sep) else text


class Mapping:
    FIRST_MAP = 45.0           # s until the first map should be there
    # RTAB-Map writes the rest of its database when it is stopped. ros2 launch would kill it after 10 s
    SAVE_TIME = 60

    def __init__(self, source, files, take_arm=None, stop_arm=None, before=None, after=None, launch_folder=LAUNCH_FOLDER,
                 programs=running_programs, popen=subprocess.Popen, annotations=None):
        """take_arm(): moves the arm into the pose for 3D mapping, keeps it there and returns a function that gives it
                       back. Raises Refused.
        stop_arm(): ends that movement
        before(), after(): around every mapping, e.g. to stop what needs the computer's power
        annotations: the AnnotationStore of the map: saved with it, empty at a new mapping"""
        self.source, self.files, self.annotations = source, files, annotations
        self.take_arm = take_arm or (lambda: lambda: None)
        self.stop_arm = stop_arm or (lambda: None)
        self.before, self.after = before or (lambda: None), after or (lambda: None)
        self.launch_folder, self.programs, self.popen = Path(launch_folder), programs, popen
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.thread = None
        self.state, self.mode, self.text = IDLE, None, ''
        self.map_mode = None           # which kind of mapping the present map is from, None: not started here
        self.saved = None              # the map message that was saved last

    # ------------------------------------------------------------------ for the user interface

    @property
    def unsaved(self):
        """True if there is a map that a new mapping would replace."""
        now, saved = self.source.map_msg, self.saved
        if now is None or now is saved:
            return False
        return saved is None or (now.info.width, now.info.height) != (saved.info.width, saved.info.height) \
            or now.data != saved.data

    def start(self, mode):
        """Starts in the background. Raises Refused if it cannot start now."""
        with self.lock:
            if self.state != IDLE:
                raise Refused('A mapping already runs')
            others = self.programs()
            if others or self.source.frame() == MAP:
                raise Refused(f'Another mapping program already runs ({", ".join(others) or "on another computer"}). '
                              'Stop it where it was started')
            if not self.source.has_scan():
                raise Refused('No lidar data. Is the robot stack running?')
            self.state, self.mode, self.text = STARTING, mode, f'Starting the {mode} mapping ...'
            self.stop_event.clear()
            self.thread = threading.Thread(target=self.run, args=(mode,), daemon=True)
            self.thread.start()

    def stop(self, wait=False):
        with self.lock:
            if self.state != IDLE:
                self.stop_event.set()
            if self.state == STARTING and self.mode == '3D':
                self.stop_arm()
        if wait and self.thread is not None:
            self.thread.join()

    def save(self, name):
        """Saves the present map. Raises Refused."""
        with self.lock:
            in_3d = self.map_mode == '3D'
            if in_3d and self.state != IDLE:
                raise Refused('Please stop the 3D mapping first: its database is only complete then')
            msg = self.source.map_msg
            files = self.files.save(name, msg, with_database=in_3d)
            self.saved = msg
            self.text = 'Saved:\n' + '\n'.join(short(f) for f in files)      # one per line: the side bar is narrow
            if self.annotations is not None:
                origin = msg.info.origin.position
                self.annotations.note_map(MAP, round(msg.info.resolution, 6), [origin.x, origin.y])
                try:
                    self.annotations.save_as(name)
                    self.text += f'\n{short(self.annotations.path(name.strip()))}'
                except Refused as e:
                    self.text += f'\nThe drawings in it are NOT saved: {e}'

    # ------------------------------------------------------------------ in the background

    def run(self, mode):
        process, give_back, prepared = None, None, False
        text = f'{mode} mapping stopped.'
        try:
            if mode == '3D':
                copy = self.files.back_up_database()      # before anything else: RTAB-Map deletes the old one
                note = f' The last 3D map was copied to {copy}.' if copy else ''
                self.text = 'The arm moves to the pose for 3D mapping ...' + note
                give_back = self.take_arm()
            else:
                note = ''
            if self.stop_event.is_set():
                return
            prepared = True
            self.before()
            if self.annotations is not None:
                copy = self.annotations.new_mapping()
                if copy:
                    note += f' The drawings of the last map were copied to {copy}.'
            self.source.forget_map()
            self.map_mode = mode
            self.text = f'Waiting for the first {mode} map ...{note}'
            with open(LOG, 'w') as log:
                process = self.popen(
                    ['ros2', 'launch', str(self.launch_folder / LAUNCH_FILES[mode]),
                     f'sigterm_timeout:={self.SAVE_TIME}', f'sigkill_timeout:={self.SAVE_TIME}'],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            started = time.monotonic()
            while not self.stop_event.wait(0.3):
                if process.poll() is not None:
                    text = f'The {mode} mapping has ended by itself (code {process.returncode}), see {LOG}'
                    return
                dead = self.dead_program()
                if dead:
                    text = f'The {mode} mapping has ended by itself: "{dead}" has crashed, see {LOG}'
                    return
                if self.state == RUNNING:
                    continue
                if self.source.map_msg is not None:
                    self.state, self.text = RUNNING, f'{mode} mapping runs.{note}'
                elif time.monotonic() - started > self.FIRST_MAP:
                    self.text = f'Still no {mode} map after {self.FIRST_MAP:.0f} s, see {LOG}'
        except Refused as e:
            text = f'{mode} mapping not started: {e}'
        except Exception as e:
            text = f'{mode} mapping failed: {e}'
        finally:
            self.state = STOPPING
            self.text = f'Stopping the {mode} mapping ...'
            for step in (lambda: process and self.end(process), give_back, self.after if prepared else None):
                try:
                    if step is not None:
                        step()
                except Exception as e:
                    text += f' (Error while stopping: {e})'
            if self.unsaved and prepared:
                text += ' The latest state of the map is not saved.'
            self.text, self.state = text, IDLE

    @staticmethod
    def dead_program():
        """Name of a program that has crashed: the launch file itself goes on running with the rest of them."""
        with open(LOG, errors='replace') as f:
            found = re.search(r'\[ERROR\] \[(\S+)-\d+\]: process has died', f.read())
        return found and found.group(1)

    def end(self, process):
        """The launch file and everything it started. How they end does not matter: slam_toolbox often crashes then."""
        for sig, seconds in ((signal.SIGINT, self.SAVE_TIME), (signal.SIGTERM, 10.0), (signal.SIGKILL, 5.0)):
            try:
                os.killpg(process.pid, sig)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=seconds)
                break
            except subprocess.TimeoutExpired:
                continue
        try:
            os.killpg(process.pid, signal.SIGKILL)          # whatever the launch file has left behind
        except ProcessLookupError:
            pass
