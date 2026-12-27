"""Starts and stops the mapping programs: slam_toolbox for 2D, RTAB-Map for 3D. One at a time.

Both send `/map` and the transform map -> odom, two of them would fight each other. Only the vendor's inner launch files
are used: the outer ones (slam.launch.py ...) start the motor, camera and lidar drivers a second time.

The arm and the grip suggestions belong to the panel, they are handed in as functions.
"""
import math
import os
import re
import signal
import subprocess
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

from jetauto_panel.navigation.map_files import Refused
from jetauto_panel.navigation.map_source import MAP, ODOM

IDLE, STARTING, RUNNING, STOPPING = 'idle', 'starting', 'running', 'stopping'
LAUNCH_FOLDER = Path.home() / 'ros2_ws/src/slam/launch/include'
# 2D: our own, the vendor's inner one keeps every scan
SLAM_LAUNCH = Path(__file__).resolve().parents[3] / 'launch' / 'slam_2d.launch.py'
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
    KEEP_EVERY = 20.0          # s between two saves of the last map
    KEEP_AFTER = 0.1           # m or rad the robot must have moved for another one
    LOOK_EVERY = 2.0           # s between two tries to find the robot in the stored map
    # RTAB-Map writes the rest of its database when it is stopped. ros2 launch would kill it after 10 s
    SAVE_TIME = 60

    def __init__(self, source, files, take_arm=None, stop_arm=None, before=None, after=None, launch_folder=LAUNCH_FOLDER,
                 programs=running_programs, popen=subprocess.Popen, annotations=None, memory=None, slam=None,
                 find=None):
        """take_arm(): moves the arm into the pose for 3D mapping, keeps it there and returns a function that gives it
                       back. Raises Refused.
        stop_arm(): ends that movement
        before(), after(): around every mapping, e.g. to stop what needs the computer's power
        annotations: the AnnotationStore of the map: saved with it, empty at a new mapping
        memory: the MapMemory, with slam (SlamClient) and find(stored) -> the robot's place (x, y, yaw) in a stored map
        or None: a 2D mapping can go on in a stored map, and is remembered"""
        self.source, self.files, self.annotations = source, files, annotations
        self.memory, self.slam, self.find = memory, slam, find
        self.stored = None              # the map that the starting mapping goes on in
        self.place = None               # where the robot is in it, None: it is looked for
        self.carry = None               # for a redrawn map: map -> odom (4 x 4) of the one before, to move the drawings
        self.updating = True            # 2D: new scans change the stored map ("Update map")
        self.only_find = False          # the running mapping does not change its map
        self.thorough = False           # "Find the robot" was asked for while it is looked for
        self.discard = False            # the running mapping ends without saving its map
        self.kept_at, self.kept_where = 0.0, None
        self.take_arm = take_arm or (lambda: lambda: None)
        self.stop_arm = stop_arm or (lambda: None)
        self.before, self.after = before or (lambda: None), after or (lambda: None)
        self.launch_folder, self.programs, self.popen = Path(launch_folder), programs, popen
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.no_auto_start = threading.Event()      # see start_when_ready()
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

    def start(self, mode, stored=None, place=None, carry=None):
        """Starts in the background. Raises Refused if it cannot start now. stored: a map of the memory to go on in,
        once the robot is found in it, or at once if its place (x, y, yaw) in it is given. carry: see redraw()."""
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
            self.stored = stored if mode == '2D' else None
            self.place, self.carry = place, carry
            self.only_find = self.stored is not None and not self.updating
            self.thorough = self.discard = False
            self.kept_where = None
            self.stop_event.clear()
            self.thread = threading.Thread(target=self.run, args=(mode,), daemon=True)
            self.thread.start()

    def start_when_ready(self, mode, settle=2.0, period=1.0, patience=60.0):
        """Starts the mapping as soon as it can, for the start of the panel: the lidar takes a moment. In the
        background. Gives up after `patience` s, and if stop() is called."""
        def waiting():
            end = time.monotonic() + patience
            pause = settle           # another mapping program's transform has to arrive first, to be noticed
            while not self.no_auto_start.wait(pause) and self.state == IDLE:
                pause = period
                try:
                    self.start(mode, stored=self.memory.load() if self.memory and mode == '2D' else None)
                except Refused as e:
                    last = time.monotonic() > end
                    self.text = f'{mode} mapping not started{"" if last else " yet"}: {e}'
                    if last:
                        return
            if self.no_auto_start.is_set() and self.state != IDLE:
                self.stop()          # stopped while it was starting
        self.no_auto_start.clear()
        threading.Thread(target=waiting, daemon=True).start()

    def stop(self, wait=False):
        self.no_auto_start.set()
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
            if self.memory is not None and not in_3d and self.state == RUNNING:
                path = self.files.maps / name.strip()
                if self.only_find:                          # the state is the one it was loaded with
                    opens = self.memory.copy_last(path)
                else:
                    opens = self.slam.serialize(path)       # to open it again later
                if opens:
                    self.memory.write_picture(path, msg, name.strip())
                else:
                    self.text += '\nIt cannot be opened again later: the mapping program did not save its state'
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
            place = self.place
            resumed = self.stored is not None and self.stored.path.parent == self.memory.folder
            if self.stored is not None:
                self.hide_drawings(True)               # they are places in a map that is not shown yet
                if place is None:
                    place = self.look_for_place()
                if place is None:
                    return
                self.source.hold_map = True            # nothing is shown before the stored map is loaded
                self.memory.back_up_last()
            prepared = True
            self.before()
            if self.carry is not None:
                self.hide_drawings(True)
            elif self.annotations is not None and not resumed:
                copy = self.annotations.new_mapping()
                if copy:
                    note += f' The drawings of the last map were copied to {copy}.'
            self.source.forget_map()
            self.map_mode = mode
            self.text = f'Waiting for the first {mode} map ...{note}'
            maps_before = self.source.maps_received if self.stored is not None else 0
            if mode == '3D':
                command = [str(self.launch_folder / 'rtabmap.launch.py'), f'sigterm_timeout:={self.SAVE_TIME}',
                           f'sigkill_timeout:={self.SAVE_TIME}']
            else:        # its localization mode does not react to Ctrl+C
                self.only_find = self.stored is not None and not self.updating
                command = [str(SLAM_LAUNCH), f'update:={str(not self.only_find).lower()}', 'sigterm_timeout:=3',
                           'sigkill_timeout:=3']
            with open(LOG, 'w') as log:
                process = self.popen(['ros2', 'launch', *command], stdout=log, stderr=subprocess.STDOUT,
                                     start_new_session=True)
            if self.stored is not None:
                self.text = 'Loading the map ...'
                # only a program that has sent a map is surely there: asked earlier, one that just ended may be asked
                end = time.monotonic() + self.FIRST_MAP
                while self.source.maps_received == maps_before and time.monotonic() < end:
                    if self.stop_event.wait(0.1):
                        return
                if not self.slam.deserialize(self.stored.path, place, self.only_find):
                    text = f'The stored map could not be loaded, see {LOG}. "New map" starts an empty one'
                    return
                self.source.forget_map()
                self.source.hold_map = False
                self.open_drawings(self.stored.drawings)
                self.hide_drawings(False)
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
                    if mode == '2D' and time.monotonic() - self.kept_at > self.KEEP_EVERY and self.moved():
                        self.keep()
                    continue
                if self.source.map_msg is not None:
                    if self.carry is not None:
                        now = self.source.correction()
                        if now is None:
                            continue
                        if self.annotations is not None:
                            self.annotations.move(now @ np.linalg.inv(self.carry))
                        self.hide_drawings(False)
                        self.carry = None
                    what = 'The map is not updated.' if self.only_find else f'{mode} mapping runs.'
                    self.state, self.text = RUNNING, what + note
                elif time.monotonic() - started > self.FIRST_MAP:
                    self.text = f'Still no {mode} map after {self.FIRST_MAP:.0f} s, see {LOG}'
        except Refused as e:
            text = f'{mode} mapping not started: {e}'
        except Exception as e:
            text = f'{mode} mapping failed: {e}'
        finally:
            if mode == '2D' and self.state == RUNNING and not self.discard and process is not None \
                    and process.poll() is None:
                self.keep()                  # while the program still runs
            self.source.hold_map = False
            self.hide_drawings(False)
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

    def look_for_place(self):
        """Waits until the robot is found in the stored map. None if stopped meanwhile."""
        self.text = 'Looking for the robot in the stored map ...'
        while not self.stop_event.is_set():
            place = self.find(self.stored, self.thorough)
            if place is not None:
                return place
            self.text = ('Looking for the robot in the stored map: not sure yet where it is. Driving a little helps. '
                         '"New map" starts an empty one instead')
            self.stop_event.wait(self.LOOK_EVERY)
        return None

    def hide_drawings(self, hidden):
        if self.annotations is not None:
            self.annotations.hide(hidden)

    def open_drawings(self, name):
        """Those that belong to the loaded map."""
        if self.annotations is None:
            return
        self.annotations.warning = ''
        if name != 'current' and self.annotations.path(name).exists():
            try:
                self.annotations.open(name)
            except Refused as e:
                self.annotations.warning = str(e)

    def restart(self, name=None):
        """Ends the mapping that runs and starts a 2D one: in the saved map `name`, or a new empty one if None.
        In the background. Raises Refused if there is no such map."""
        stored = None
        if name is not None:
            stored = self.memory.load(name)
            if stored is None:
                raise Refused(f'The map "{name}" cannot be opened')
        else:
            self.updating = True             # an empty map that is not updated would stay empty
        self.again(lambda: stored, forget=name is None)

    def redraw(self):
        """A new map of the same place, the drawings are moved into it. For a map that has become wrong or large.
        Raises Refused if the robot's place in the present map is not known."""
        old = self.source.correction() if self.state == RUNNING and self.mode == '2D' else None
        if old is None:
            raise Refused('The robot has to be shown in the map that runs, else the drawings cannot be moved')
        self.updating = True
        self.again(lambda: None, forget=True, carry=old)

    def set_updating(self, on):
        """"Update map": off, the robot is only found in the stored map, which stays as it is. A running mapping is
        started again for it, at the robot's present place. Raises Refused."""
        on = bool(on)
        if on == self.updating:
            return
        running = self.state != IDLE and self.mode == '2D' and self.memory is not None
        if not running or (self.state == STARTING and self.stored is not None):
            self.updating = on               # taken when the program starts
            return
        where = self.source.robot(MAP) if self.state == RUNNING else None
        if where is None:
            raise Refused('Please wait until the robot is shown in the map')
        self.updating = on                   # before the running one ends: it keeps its map as it was started
        self.again(self.memory.load, place=(float(where[0, 3]), float(where[1, 3]),
                                            math.atan2(where[1, 0], where[0, 0])))

    def find_robot(self):
        """"Find the robot": searches it in the stored map, more thoroughly than at the start. In the background."""
        if self.state == STARTING and self.stored is not None:
            self.thorough = True
            return
        if self.state != RUNNING or self.mode != '2D' or self.memory is None:
            raise Refused('The 2D mapping does not run')

        def work():
            stored = self.memory.load()
            if stored is None:
                self.text = 'There is no stored map yet.'
                return
            self.text = 'Searching the robot in the stored map ...'
            place = self.find(stored, True)
            if place is None:
                self.text = ('The robot was not found for sure: the map is unchanged. Drive to where more walls are '
                             'seen and try again.')
                return
            self.discard = True              # what runs has the robot at a wrong place
            self.again(lambda: stored, place=place)
        threading.Thread(target=work, daemon=True).start()

    def again(self, stored, place=None, carry=None, forget=False):
        """Stops, then starts the 2D mapping in stored() (asked after the stop, the last map is written then)."""
        def work():
            self.stop(wait=True)
            if forget and self.memory is not None:
                self.memory.forget_last()
            end = time.monotonic() + 10
            while self.source.frame() == MAP and time.monotonic() < end:
                time.sleep(0.2)                    # the ended mapping's transform is still there
            try:
                self.start('2D', stored=stored(), place=place, carry=carry)
            except Refused as e:
                self.hide_drawings(False)
                self.text = f'2D mapping not started: {e}'
        threading.Thread(target=work, daemon=True).start()

    def moved(self):
        """True if the robot has moved since the map was kept."""
        now = self.source.robot(ODOM)
        if now is None or self.kept_where is None:
            return True
        then = self.kept_where
        return math.hypot(*(now[:2, 3] - then[:2, 3])) > self.KEEP_AFTER \
            or math.acos(max(-1.0, min(1.0, float(now[:2, 0] @ then[:2, 0])))) > self.KEEP_AFTER

    def keep(self):
        """Remembers the present map as the last one. A failure only ends up in the log: it is tried again. A map that
        is not updated stays as it is."""
        self.kept_at = time.monotonic()
        msg = self.source.map_msg
        if self.memory is None or msg is None or self.only_find:
            return
        try:
            drawings = 'current' if self.annotations is None else self.annotations.name
            if self.memory.keep_last(self.slam.serialize, msg, drawings):
                self.kept_where = self.source.robot(ODOM)
        except Exception as e:
            print(f'The last map was not saved: {e}', flush=True)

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
