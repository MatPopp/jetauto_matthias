"""Saving maps, without ever overwriting one. No ROS node.

2D: NAME.pgm + NAME.yaml, the format of the ROS map server, in the folder where the vendor's navigation looks for them.
3D: the database of RTAB-Map. It always works on ~/.ros/rtabmap.db and deletes that file when a new mapping starts.
"""
import os
import re
import shutil
import time
from pathlib import Path

import numpy as np

from jetauto_panel.navigation.conversions import pose_matrix, yaw_of

FREE, OCCUPIED = 25, 65        # percent, as the map saver of ROS
RESERVE = 1_000_000_000        # bytes that must stay free on the disk


class Refused(Exception):
    """Nothing was written or started. The text is for the user."""


class MapFiles:
    def __init__(self, maps=None, ros_home=None):
        self.maps = Path(maps or Path.home() / 'ros2_ws/src/slam/maps')
        ros_home = Path(ros_home or Path.home() / '.ros')
        self.database = ros_home / 'rtabmap.db'
        self.databases = ros_home / 'rtabmap_maps'          # saved under a name
        self.backups = ros_home / 'rtabmap_backups'         # saved automatically before a new 3D mapping
        self.annotation_backups = ros_home / 'annotation_backups'   # drawings in a map, before a new mapping

    def check_name(self, name):
        name = name.strip()
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,60}', name):
            raise Refused('Please give a name of letters, digits, "-" and "_"')
        if name == 'current':                                # current.annotations.json is the unsaved work
            raise Refused('Please take another name than "current"')
        for path in (self.maps / f'{name}.pgm', self.maps / f'{name}.yaml', self.databases / f'{name}.db',
                     self.maps / f'{name}.annotations.json'):
            if path.exists():
                raise Refused(f'There already is a map "{name}", please take another name')
        return name

    def save(self, name, msg, with_database=False):
        """Writes the nav_msgs/OccupancyGrid, and the 3D database if wanted. Returns the written files."""
        name = self.check_name(name)
        if msg is None or not msg.info.width or not msg.info.height:
            raise Refused('There is no map to save')
        if not self.maps.is_dir():
            raise Refused(f'The folder {self.maps} does not exist')
        written = []
        try:
            if with_database:
                written.append(self._copy_database(self.databases / f'{name}.db'))
            for suffix, content in (('.pgm', pgm(msg)), ('.yaml', yaml_text(name, msg).encode())):
                path = self.maps / (name + suffix)
                with open(path, 'xb') as f:                 # x: fails if the file exists
                    written.append(path)
                    f.write(content)
        except OSError as e:
            for path in written:                            # only what was written just now
                path.unlink(missing_ok=True)
            raise Refused(f'The map could not be saved: {e}')
        return written

    def back_up_database(self):
        """Copies the 3D database of the last mapping. None if there is none or if there already is a copy of it."""
        if not self.database.exists():
            return None
        now = self.database.stat()
        for folder in (self.databases, self.backups):
            for path in folder.glob('*.db') if folder.is_dir() else ():
                copy = path.stat()
                if (copy.st_size, copy.st_mtime_ns) == (now.st_size, now.st_mtime_ns):
                    return None
        stamp = time.strftime('%Y-%m-%d_%H-%M-%S', time.localtime(now.st_mtime))
        path, n = self.backups / f'rtabmap_{stamp}.db', 1
        while path.exists():
            n += 1
            path = self.backups / f'rtabmap_{stamp}_{n}.db'
        try:
            return self._copy_database(path)
        except OSError as e:
            raise Refused(f'The last 3D map could not be copied ({e}). A new 3D mapping would delete it')

    def _copy_database(self, path):
        if not self.database.exists():
            raise OSError(f'{self.database} does not exist')
        path.parent.mkdir(parents=True, exist_ok=True)
        if shutil.disk_usage(path.parent).free < self.database.stat().st_size + RESERVE:
            raise OSError('not enough space on the disk')
        part = path.with_suffix('.part')
        try:
            shutil.copy2(self.database, part)               # keeps the time, back_up_database() compares it
            if part.stat().st_size != self.database.stat().st_size:
                raise OSError('the copy is not complete')
            os.link(part, path)                             # unlike rename: fails if the file exists
        finally:
            part.unlink(missing_ok=True)
        return path


def pgm(msg):
    """The picture of the map server: white = free, black = occupied, gray = unknown, first row = largest y."""
    cells = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
    gray = np.full(cells.shape, 205, np.uint8)
    gray[(cells >= 0) & (cells <= FREE)] = 254
    gray[cells >= OCCUPIED] = 0
    return b'P5\n%d %d\n255\n' % (msg.info.width, msg.info.height) + gray[::-1].tobytes()


def yaml_text(name, msg):
    origin = pose_matrix(msg.info.origin.position, msg.info.origin.orientation)
    return (f'image: {name}.pgm\nmode: trinary\nresolution: {round(msg.info.resolution, 6)}\n'
            f'origin: [{origin[0, 3]:.6g}, {origin[1, 3]:.6g}, {yaw_of(origin):.6g}]\n'
            f'negate: 0\noccupied_thresh: {OCCUPIED / 100}\nfree_thresh: {FREE / 100}\n')
