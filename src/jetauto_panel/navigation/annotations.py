"""What is put into the map: target poses, the ordered pose list, areas of interest, and containers and floor objects.
No ROS node, no Panel.

One store for all browser pages. Every change is written at once to FOLDER/NAME.annotations.json, NAME is `current`
until the work is saved under a name. Positions are in metres in the frame of the map, angles in rad.
Containers and objects are placed by hand or sent by a detector: set_detections(). (feature_definitions/map_annotations.md)
"""
import json
import math
import os
import re
import threading
import time
from dataclasses import asdict, dataclass, replace
from pathlib import Path

from jetauto_panel.navigation.map_files import Refused

VERSION = 1
CURRENT = 'current'
CONTAINER, OBJECT = 'container', 'object'
MANUAL = 'manual'              # source of a marker placed by hand
MOVED = 0.03                   # m, a detection that moves less than this stays where it was: no new file each time
MIN_SIDE = 0.1                 # m, a smaller rectangle was not meant
MIN_AREA = 0.02                # m2, the same for a free-hand outline
THINNED = 0.03                 # m, a free-hand outline may move by this much when points are left out
NOT_WRITTEN = 'The annotations are not saved'
RESTARTED = ('These positions are from before the panel was restarted: they only fit again once their map can be '
             'opened again.')


@dataclass(frozen=True)
class Pose:
    id: int
    name: str
    x: float
    y: float
    yaw: float


@dataclass(frozen=True)
class Area:
    id: int
    name: str
    kind: str                  # 'rect' or 'free'
    points: list               # [[x, y], ...] of the outline, closed from the last to the first

    def size(self):
        """In m2."""
        return polygon_size(self.points)

    def contains(self, x, y):
        inside = False
        for (ax, ay), (bx, by) in zip(self.points, self.points[1:] + self.points[:1]):
            if (ay > y) != (by > y) and x < ax + (y - ay) / (by - ay) * (bx - ax):
                inside = not inside
        return inside


@dataclass(frozen=True)
class Marker:
    id: int
    kind: str                  # CONTAINER or OBJECT
    x: float
    y: float
    label: str = ''
    source: str = MANUAL       # or the name of the detector
    key: str = ''              # the id the detector gave it


def polygon_size(points):
    return abs(sum(ax * by - bx * ay for (ax, ay), (bx, by) in zip(points, points[1:] + points[:1]))) / 2


def thin(points, tolerance=THINNED):
    """The line with as few of its points as possible, none left out is further than `tolerance` from it (Douglas-Peucker)."""
    if len(points) < 3:
        return points
    (ax, ay), (bx, by) = points[0], points[-1]
    length = math.hypot(bx - ax, by - ay)

    def off(p):
        if length == 0:
            return math.hypot(p[0] - ax, p[1] - ay)
        return abs((bx - ax) * (p[1] - ay) - (by - ay) * (p[0] - ax)) / length
    far = max(range(1, len(points) - 1), key=lambda i: off(points[i]))
    if off(points[far]) <= tolerance:
        return [points[0], points[-1]]
    return thin(points[:far + 1], tolerance)[:-1] + thin(points[far:], tolerance)


class AnnotationStore:
    def __init__(self, folder=None, backups=None):
        """folder: where the files are, None = only in memory. Goes on with the unsaved work that is there.
        backups: where new_mapping() puts its copies, else beside the files."""
        self.folder = None if folder is None else Path(folder)
        self.backups = self.folder if backups is None else Path(backups)
        self.lock = threading.RLock()
        self.revision = 0
        self.hidden = False                    # not shown: their map is not there yet
        self.name, self.warning = CURRENT, ''
        self.map_info = dict(frame=None, resolution=None, origin=None)     # of the map the positions belong to
        self.poses, self.pose_list = {}, []                               # id -> Pose, ids in the wanted order
        self.areas, self.markers = {}, {}                                 # id -> Area, id -> Marker
        self.ignored = set()                   # (source, key) of detections the user has deleted
        self.next_id = 1
        if self.folder is not None and self.path(CURRENT).exists():
            try:
                self.open(CURRENT)
            except Refused as e:
                # keep the broken file, the next change would overwrite it
                os.replace(self.path(CURRENT), self.path(CURRENT).with_suffix('.broken'))
                self.warning = str(e)

    def path(self, name):
        return self.folder / f'{name}.annotations.json'

    def note_map(self, frame, resolution=None, origin=None):
        """The map that is shown. Written with the next change."""
        with self.lock:
            self.map_info = dict(frame=frame, resolution=resolution, origin=origin)

    @property
    def unsaved(self):
        """True if something was drawn or placed by hand that is not saved under a name."""
        with self.lock:
            return self.name == CURRENT and bool(self.poses or self.areas
                                                 or any(m.source == MANUAL for m in self.markers.values()))

    def hide(self, hidden):
        with self.lock:
            if hidden != self.hidden:
                self.hidden = hidden
                self.revision += 1

    def warn_restarted(self):
        """The panel has started: nothing that was drawn before fits its map any more."""
        with self.lock:
            if self.poses or self.areas or self.markers:
                self.warning = self.warning or RESTARTED

    def new_mapping(self):
        """Starts empty, the positions of another mapping mean nothing. Unsaved work is copied first; returns the copy
        or None. Raises Refused if that fails, then nothing changes."""
        with self.lock:
            copy = None
            if self.folder is not None and self.unsaved:
                stamp = time.strftime('%Y-%m-%d_%H-%M-%S')
                copy, n = self.backups / f'annotations_{stamp}.json', 1
                while copy.exists():
                    n += 1
                    copy = self.backups / f'annotations_{stamp}_{n}.json'
                try:
                    self.backups.mkdir(parents=True, exist_ok=True)
                    copy.write_text(json.dumps(self._data(), indent=1))
                except OSError as e:
                    raise Refused(f'The drawings in the map could not be copied ({e})')
            self.name, self.warning = CURRENT, ''
            self.map_info = dict(frame=None, resolution=None, origin=None)
            self.poses, self.pose_list, self.areas, self.markers, self.ignored = {}, [], {}, {}, set()
            self._changed()
            return copy

    def move(self, matrix):
        """Everything goes to where it is in a new map of the same place. matrix: 4 x 4, old map -> new map. What was
        opened from a saved file is not changed in it, it goes on as unsaved work."""
        turn = math.atan2(matrix[1][0], matrix[0][0])

        def at(x, y):
            return (float(matrix[0][0] * x + matrix[0][1] * y + matrix[0][3]),
                    float(matrix[1][0] * x + matrix[1][1] * y + matrix[1][3]))
        with self.lock:
            self.name = CURRENT
            self.poses = {i: replace(p, x=at(p.x, p.y)[0], y=at(p.x, p.y)[1],
                                     yaw=math.atan2(math.sin(p.yaw + turn), math.cos(p.yaw + turn)))
                          for i, p in self.poses.items()}
            self.areas = {i: replace(a, points=[list(at(*q)) for q in a.points]) for i, a in self.areas.items()}
            self.markers = {i: replace(m, x=at(m.x, m.y)[0], y=at(m.x, m.y)[1]) for i, m in self.markers.items()}
            self._changed()

    def add_pose(self, x, y, yaw):
        with self.lock:
            pose = Pose(self.next_id, f'Pose {self.next_id}', float(x), float(y),
                        math.atan2(math.sin(yaw), math.cos(yaw)))
            self.next_id += 1
            self.poses[pose.id] = pose
            self._changed()
            return pose

    def delete_pose(self, pose_id):
        with self.lock:
            if self.poses.pop(pose_id, None) is not None:
                self.pose_list = [i for i in self.pose_list if i != pose_id]
                self._changed()

    def add_to_list(self, pose_id):
        """A pose can be in the list more than once, for example to come back to it."""
        with self.lock:
            if pose_id in self.poses:
                self.pose_list.append(pose_id)
                self._changed()

    def remove_from_list(self, index):
        with self.lock:
            if 0 <= index < len(self.pose_list):
                del self.pose_list[index]
                self._changed()

    def move_in_list(self, index, step):
        """Moves the entry `step` places, returns where it is then."""
        with self.lock:
            to = index + step
            if not (0 <= index < len(self.pose_list) and 0 <= to < len(self.pose_list)):
                return index
            self.pose_list.insert(to, self.pose_list.pop(index))
            self._changed()
            return to

    def add_area(self, kind, points):
        """The area, or None if the drawing is too small to be meant."""
        points = [[round(float(x), 3), round(float(y), 3)] for x, y in points]
        if kind == 'rect':
            (ax, ay), (bx, by) = points[0], points[-1]          # two opposite corners
            if min(abs(bx - ax), abs(by - ay)) < MIN_SIDE:
                return None
            points = [[ax, ay], [bx, ay], [bx, by], [ax, by]]
        else:
            points = thin(points)
            if len(points) < 3 or polygon_size(points) < MIN_AREA:
                return None
        with self.lock:
            area = Area(self.next_id, f'Area {self.next_id}', kind, points)
            self.next_id += 1
            self.areas[area.id] = area
            self._changed()
            return area

    def rename_area(self, area_id, name):
        name = str(name).strip()[:60]
        with self.lock:
            if name and area_id in self.areas and self.areas[area_id].name != name:
                self.areas[area_id] = replace(self.areas[area_id], name=name)
                self._changed()

    def delete_area(self, area_id):
        with self.lock:
            if self.areas.pop(area_id, None) is not None:
                self._changed()

    def add_marker(self, kind, x, y, label=''):
        if kind not in (CONTAINER, OBJECT):
            raise ValueError(f'no kind of marker: {kind}')
        with self.lock:
            marker = Marker(self.next_id, kind, float(x), float(y), label)
            self.next_id += 1
            self.markers[marker.id] = marker
            self._changed()
            return marker

    def delete_marker(self, marker_id):
        """A deleted detection does not come back when the detector sends it again."""
        with self.lock:
            marker = self.markers.pop(marker_id, None)
            if marker is not None:
                if marker.source != MANUAL:
                    self.ignored.add((marker.source, marker.key))
                self._changed()

    def set_detections(self, source, items):
        """All that the detector `source` sees: [{"id", "kind", "x", "y", "label"}], label may be left out. Replaces
        what it sent before. An item with the same id stays the same marker."""
        try:
            source = str(source).strip()
            if not source or source == MANUAL:
                raise ValueError(f'the source needs a name other than "{MANUAL}"')
            found = {}
            for item in items:
                kind, x, y = item['kind'], float(item['x']), float(item['y'])
                if kind not in (CONTAINER, OBJECT) or not (math.isfinite(x) and math.isfinite(y)):
                    raise ValueError(f'not a container or object at a place: {item}')
                found[str(item['id'])] = (kind, x, y, str(item.get('label', ''))[:60])
        except (KeyError, TypeError, ValueError, AttributeError) as e:
            raise Refused(f'Detections not taken: {e!r}')
        with self.lock:
            before = {m.key: m for m in self.markers.values() if m.source == source}
            markers = {i: m for i, m in self.markers.items() if m.source != source}
            next_id = self.next_id
            for key, (kind, x, y, label) in found.items():
                if (source, key) in self.ignored:
                    continue
                old = before.get(key)
                if old is None:
                    marker, next_id = Marker(next_id, kind, x, y, label, source, key), next_id + 1
                else:
                    if math.hypot(x - old.x, y - old.y) < MOVED:
                        x, y = old.x, old.y
                    marker = replace(old, kind=kind, x=x, y=y, label=label)
                markers[marker.id] = marker
            if markers != self.markers:
                self.markers, self.next_id = markers, next_id
                self._changed()

    def apply_message(self, text, frame):
        """The message of a detector as JSON: {"source", "frame", "objects": [...]}. `frame` is the one shown now:
        positions in another one would be drawn at the wrong place."""
        try:
            data = json.loads(text)
            source, sent_in, items = data['source'], data['frame'], data['objects']
        except (ValueError, KeyError, TypeError) as e:
            raise Refused(f'Detections not taken: {e!r}')
        if frame is None:
            raise Refused(f'Detections of "{source}" not taken: the mapping has ended, the map shown is an old one')
        if sent_in != frame:
            raise Refused(f'Detections of "{source}" not taken: they are in the frame "{sent_in}", shown is "{frame}"')
        self.set_detections(source, items)

    def save_as(self, name):
        """Saves under a new name and goes on there. Never overwrites a file."""
        name = self._check(name)
        with self.lock:
            if self.path(name).exists():
                raise Refused(f'There already are annotations "{name}", please take another name')
            old, self.name = self.name, name
            try:
                self._write()
            except OSError as e:
                self.name = old
                raise Refused(f'Not saved: {e}')
            if old == CURRENT:
                self.path(CURRENT).unlink(missing_ok=True)

    def open(self, name):
        """Replaces everything with the file. If that fails, nothing changes."""
        name = self._check(name, allow_current=True)
        try:
            data = json.loads(self.path(name).read_text())
            if data['version'] != VERSION:
                raise ValueError(f'version {data["version"]} is not known')
            poses = {p['id']: Pose(**p) for p in data['poses']}
            pose_list = [i for i in data['pose_list'] if i in poses]
            areas = {a['id']: Area(**a) for a in data['areas']}
            markers = {m['id']: Marker(**m) for m in data['markers']}
            ignored = {tuple(i) for i in data.get('ignored', [])}
            info = data['map']
            next_id = max([data['next_id']] + [i + 1 for i in [*poses, *areas, *markers]])
        except FileNotFoundError:
            raise Refused(f'There are no annotations "{name}"')
        except (OSError, ValueError, KeyError, TypeError) as e:
            raise Refused(f'The annotations "{name}" cannot be read: {e}')
        with self.lock:
            self.name, self.poses, self.pose_list, self.next_id = name, poses, pose_list, next_id
            self.map_info, self.areas, self.markers, self.ignored = info, areas, markers, ignored
            self.warning = ('These positions were drawn without a map: they do not fit any more if the robot was '
                            'restarted since then.' if info.get('frame') == 'odom' else '')
            self.revision += 1

    def _check(self, name, allow_current=False):
        name = name.strip()
        if self.folder is None:
            raise Refused('This store has no folder')
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,60}', name) or (name == CURRENT and not allow_current):
            raise Refused('Please give a name of letters, digits, "-" and "_"' +
                          ('' if allow_current else f', other than "{CURRENT}"'))
        return name

    def _changed(self):
        self.revision += 1
        if self.folder is not None:
            try:
                self._write()
                if self.warning.startswith(NOT_WRITTEN):
                    self.warning = ''
            except OSError as e:
                self.warning = f'{NOT_WRITTEN}: {e}'

    def _write(self):
        self.folder.mkdir(parents=True, exist_ok=True)
        part = self.path(self.name).with_suffix('.part')
        part.write_text(json.dumps(self._data(), indent=1))
        os.replace(part, self.path(self.name))          # never a half written file

    def _data(self):
        return dict(version=VERSION, name=self.name, map=self.map_info, next_id=self.next_id,
                    poses=[asdict(p) for p in self.poses.values()], pose_list=self.pose_list,
                    areas=[asdict(a) for a in self.areas.values()], markers=[asdict(m) for m in self.markers.values()],
                    ignored=sorted(self.ignored))
