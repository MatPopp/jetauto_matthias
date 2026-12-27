"""The maps the mapping can go on with (feature_definitions/map_memory.md). Files only, no ROS.

A stored map is slam_toolbox's own saved state (NAME.posegraph, NAME.data) and the picture as shown (NAME.npz), with
which the robot's place in it is found (locate.py). The last map is kept in ~/.ros/jetauto_last_map, maps saved with
"Save as" beside their pictures.
"""
import os
import shutil
from dataclasses import dataclass
from pathlib import Path

import numpy as np

SLAM_FILES = ('.posegraph', '.data')
LAST, PREVIOUS, NEW = 'last', 'previous', 'new'


@dataclass
class Stored:
    path: Path                  # without suffix
    grid: np.ndarray
    resolution: float
    origin: tuple
    drawings: str               # name of the drawings that belong to it


class MapMemory:
    def __init__(self, maps, folder=None):
        """maps: where "Save as" writes. folder: of the last map."""
        self.maps = Path(maps)
        self.folder = Path(folder or Path.home() / '.ros' / 'jetauto_last_map')

    def names(self):
        """Saved maps that can be opened."""
        return sorted(p.stem for p in self.maps.glob('*.npz') if self.complete(p.with_suffix('')))

    @staticmethod
    def complete(path):
        return all(path.with_name(path.name + suffix).exists() for suffix in (*SLAM_FILES, '.npz'))

    def write_picture(self, path, msg, drawings):
        """The nav_msgs/OccupancyGrid as shown, beside slam_toolbox's files at `path`."""
        cells = np.array(msg.data, np.int8).reshape(msg.info.height, msg.info.width)
        origin = msg.info.origin.position
        part = path.with_name(path.name + '.part.npz')
        np.savez_compressed(part, grid=cells, resolution=round(msg.info.resolution, 6), origin=(origin.x, origin.y),
                            drawings=drawings)
        os.replace(part, path.with_name(path.name + '.npz'))

    def keep_last(self, serialize, msg, drawings):
        """Writes the last map. serialize(path) -> bool: slam_toolbox's state. Returns True if it is written. The one
        of before stays whole until the new one is."""
        self.folder.mkdir(parents=True, exist_ok=True)
        new = self.folder / NEW
        if not serialize(new):
            return False
        self.write_picture(new, msg, drawings)
        if not self.complete(new):
            return False
        for suffix in (*SLAM_FILES, '.npz'):
            os.replace(self.folder / (NEW + suffix), self.folder / (LAST + suffix))
        return True

    def copy_last(self, path):
        """The last map's files under another name, for "Save as" while the map is not updated: the mapping program
        cannot write its state then. False if there is no whole last map."""
        last = self.folder / LAST
        if not self.complete(last):
            return False
        for suffix in (*SLAM_FILES, '.npz'):
            shutil.copy2(last.with_name(last.name + suffix), path.with_name(path.name + suffix))
        return True

    def load(self, name=None):
        """The saved map `name`, or the last one. None if there is none that is whole."""
        path = self.folder / LAST if name is None else self.maps / name
        if not self.complete(path):
            return None
        with np.load(path.with_name(path.name + '.npz')) as data:
            return Stored(path, data['grid'], float(data['resolution']), tuple(float(v) for v in data['origin']),
                          str(data['drawings']))

    def back_up_last(self):
        """Keeps the last map as `previous`: a wrong place found at the start must not spoil the only copy."""
        if self.complete(self.folder / LAST):
            for suffix in (*SLAM_FILES, '.npz'):
                shutil.copy2(self.folder / (LAST + suffix), self.folder / (PREVIOUS + suffix))

    def forget_last(self):
        """A new empty map was asked for: the old one stays as `previous` only."""
        self.back_up_last()
        for suffix in (*SLAM_FILES, '.npz'):
            (self.folder / (LAST + suffix)).unlink(missing_ok=True)
