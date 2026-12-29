#!/usr/bin/env python3
# encoding: utf-8
"""Where is the rim of the container that was clicked? (No ROS and no robot motion in here.)

    rim = find_rim(u, v, depth_mm, K, servo_pulses)      # raises NoRim with the reason
    print(describe(rim))

The click may be anywhere on the container: front, rim, opening or far wall. The image column through it is cut
into segments wherever the measured point jumps. The top of the front segment is the front rim; if the segment
above it ends at about the same height, it is the inside, and its top is the far rim. The same is done for columns
to both sides: a front rim is roughly horizontal, so the height most of them agree on counts.
See feature_definitions/put_into.md. Lengths in mm, frame base_link (arm/geometry.py), heights above the floor.
"""
import math
from dataclasses import dataclass, replace

import numpy as np

from jetauto_panel.arm import geometry as geo

JUMP = 40.0            # the points of two rows are further apart: something else begins
DEEP = 450.0           # the largest opening, front to back
SAME_HEIGHT = 45.0     # front and far rim differ by less
LOWEST = 25.0          # a lower rim is none
COLUMNS = 17           # so many columns are compared,
SIDE = 120.0           # up to this far to both sides of the click
AGREE = 12.0           # rims that differ by less have the same height
NEAR = 150.0           # rims in the other columns belong to the same container up to this difference in distance
HALF = 3               # a column is the median of this many pixels to both sides, too
FRONT = 60.0           # what is further from the line of the front rim is not part of the front
STRAIGHT = 10.0        # points this near to a line belong to it


class NoRim(Exception):
    """The message is the reason."""


@dataclass
class Rim:
    height: float              # of the front rim, the one most columns agree on
    highest: float             # highest point of the front in all columns, a raised flap included
    point: tuple               # (x, y) of the front rim at the click
    direction: float           # rad, from the front rim into the container, at right angles to the rim
    opening: float = None      # from the front to the far rim along `direction`; None: only an edge
    inside: float = None       # lowest height seen inside; None: only an edge
    on_inside: bool = False    # the click was on the inside, not on the front
    pixels: tuple = ()         # ((u, v), ...) of the front rim in the RGB image, from left to right
    line: tuple = ()           # ((x, y, height), ...) of the front in all columns, flaps included, from left to right
    ends: tuple = (None, None) # how far the rim goes on to the left and to the right of `point`, None: further than seen

    @property
    def distance(self):
        """From the middle of the robot, along the floor."""
        return math.hypot(*self.point)

    def moved(self, turn=0.0, shift=(0.0, 0.0)):
        """The same rim after turning everything by `turn` (rad) around the robot's middle and shifting it (mm)."""
        c, s = math.cos(turn), math.sin(turn)
        place = lambda x, y: (c * x - s * y + shift[0], s * x + c * y + shift[1])
        return replace(self, point=place(*self.point), direction=self.direction + turn,
                       line=tuple((*place(x, y), h) for x, y, h in self.line))

    def ahead(self, distance):
        """The same rim as if the robot stood `distance` before the place where the object goes in, facing it."""
        turned = self.moved(-self.direction)
        x, y = turned.place(0.0, turned.sidewards())
        return turned.moved(shift=(distance - x, -y))

    def corrected(self, seen):
        """This rim, put where a second look has `seen` its front. From nearby the inside is often hidden, so opening,
        inside height and ends stay as they were."""
        turn = math.remainder(seen.direction - self.direction, 2 * math.pi)
        if abs(turn) > math.radians(20):
            turn = 0.0                                                   # too few points
        higher = seen.height - self.height
        turned = self.moved(turn)
        rim = turned.moved(shift=(seen.point[0] - turned.point[0], seen.point[1] - turned.point[1]))
        return replace(rim, height=seen.height, highest=self.highest + higher,
                       line=tuple((x, y, h + higher) for x, y, h in rim.line))

    def place(self, inwards, sidewards=0.0):
        """(x, y) this far behind the front rim and to the left of the click."""
        c, s = math.cos(self.direction), math.sin(self.direction)
        return self.point[0] + c * inwards - s * sidewards, self.point[1] + s * inwards + c * sidewards

    def seen_at(self, xy):
        """(inwards, sidewards) of a place, the reverse of place()."""
        c, s = math.cos(self.direction), math.sin(self.direction)
        x, y = xy[0] - self.point[0], xy[1] - self.point[1]
        return c * x + s * y, -s * x + c * y

    def wall_at(self, points, reach, least=8, even=10.0):
        """How far behind the front rim (mm, negative: before it) the points (n, 2; base_link) of the lidar show the wall below it. None if
        there are too few within `reach`, or if they are no wall along the rim."""
        c, s = math.cos(self.direction), math.sin(self.direction)
        x, y = (np.asarray(points, float).reshape(-1, 2) - self.point[:2]).T
        inwards, left = c * x + s * y, -s * x + c * y
        a, b = (math.inf if end is None else end for end in self.ends)
        near = inwards[(np.abs(inwards) < reach) & (left < a) & (left > -b)]
        off = float(np.median(near)) if len(near) >= least else None
        return off if off is not None and np.median(np.abs(near - off)) < even else None

    def sidewards(self, margin=60.0):
        """How far left of the click the object goes in: 0, or away from a near end of the rim, or the middle."""
        left, right = self.ends
        high = math.inf if left is None else left - margin
        low = -math.inf if right is None else margin - right
        return (left - right) / 2 if low > high else min(max(0.0, low), high)

    def beside(self, left):
        """The same straight rim, the object goes in `left` mm further left than the click."""
        a, b = self.ends
        return replace(self, point=self.place(0.0, left), ends=(None if a is None else a - left, None if b is None else b + left))

    def touches(self, points, beside=10.0, above=10.0):
        """Is one of the points (n, 3; base_link) nearer to the container than this? Only what was seen is known.

        In front of it is nothing. From the front rim on, everything below the rim is wall, except for the opening.
        """
        c, s = math.cos(self.direction), math.sin(self.direction)
        x, y = points[:, 0] - self.point[0], points[:, 1] - self.point[1]
        inwards, left, z = c * x + s * y, -s * x + c * y, points[:, 2] - geo.FLOOR_Z
        line = np.array([(c * (a - self.point[0]) + s * (b - self.point[1]),
                          -s * (a - self.point[0]) + c * (b - self.point[1]), h) for a, b, h in self.line])
        line = line[np.argsort(line[:, 1])]
        front, top = np.interp(left, line[:, 1], line[:, 0]), np.interp(left, line[:, 1], line[:, 2])
        hit = (np.abs(inwards - front) < beside) & (z < top + above)
        behind = inwards > front
        hit |= behind & (z < (self.inside or 0.0) + above)
        if self.opening:
            low = z < self.height + above
            hit |= low & (inwards > self.opening - np.maximum(front, 0) - beside)       # a round one is round at the back, too
            for end, side in zip(self.ends, (left, -left)):
                if end is not None:
                    hit |= low & behind & (side > end - beside) & (side < end + 40)
        return bool(hit.any())


@dataclass
class _Top:
    """What one column shows."""
    column: int
    row: int
    height: float
    distance: float
    point: np.ndarray          # (x, y)
    far: np.ndarray            # (x, y) of the far rim or None
    inside: float
    on_inside: bool


def _median(a):
    """Median over the last axis without the missing readings (nan). Much faster than np.nanmedian."""
    a = np.sort(a, axis=-1)                              # nan comes last
    n = np.isfinite(a).sum(-1)
    low, high = np.maximum(n - 1, 0) // 2, np.minimum(n // 2, a.shape[-1] - 1)
    pick = lambda i: np.take_along_axis(a, i[..., None], -1)[..., 0]
    return np.where(n > 0, (pick(low) + pick(high)) / 2, np.nan)


def _measure(columns, depth, K, pulses):
    """distance, height, x, y for every row of these columns: (4, rows, columns)."""
    near = np.clip(np.asarray(columns)[:, None] + np.arange(-HALF, HALF + 1), 0, depth.shape[1] - 1)
    z = depth[:, near].astype(float)
    z[z == 0] = np.nan
    points = geo.camera_to_base(geo.unproject(near, np.arange(depth.shape[0])[:, None, None], z, K), pulses)
    x, y = points[..., 0], points[..., 1]
    return np.stack([_median(a) for a in (np.hypot(x, y), points[..., 2] - geo.FLOOR_Z, x, y)])


def _column(column, row, values):
    """The front rim in one column for a click in this row, None if there is none."""
    distance, height, x, y = values
    rows = np.nonzero(np.isfinite(distance))[0][::-1]        # from the bottom of the image upwards
    if len(rows) < 5:
        return None
    cuts = np.nonzero(np.hypot(np.diff(distance[rows]), np.diff(height[rows])) > JUMP)[0] + 1
    segments = [s for s in np.split(rows, cuts) if len(s) >= 3]
    if not segments:
        return None

    def top(k):
        return height[segments[k][-3:]].mean(), distance[segments[k][-1]]

    def is_inside(k):
        """Segment k is the inside of the container whose front is the segment below."""
        if k < 1:
            return False
        (front, near), (back, far) = top(k - 1), top(k)
        return front > LOWEST and 0 < distance[segments[k][0]] - near < DEEP and far - near < DEEP and \
            abs(back - front) < SAME_HEIGHT

    k = min(range(len(segments)), key=lambda i: np.abs(segments[i] - row).min())
    clicked_inside = is_inside(k)
    if clicked_inside:
        k -= 1
    rim_height, rim_distance = top(k)
    if rim_height < LOWEST or k + 1 >= len(segments) or distance[segments[k + 1][0]] < rim_distance:
        return None
    edge, far, inside = segments[k][-1], None, None
    if is_inside(k + 1):
        back = segments[k + 1]
        far, inside = np.array([x[back[-1]], y[back[-1]]]), float(np.sort(height[back])[:3].mean())
    return _Top(column, int(edge), float(rim_height), float(rim_distance), np.array([x[edge], y[edge]]), far, inside,
                clicked_inside)


def _across(points):
    """Direction (rad) away from the robot, at right angles to the line through the front rim's points."""
    ahead = points.mean(0)
    if len(points) < 3:
        return math.atan2(ahead[1], ahead[0])
    # The line most points are on, so that a corner and the side behind it do not turn it
    best = None
    for i in range(len(points) - 1):
        along = points[i + 1:] - points[i]
        length = np.linalg.norm(along, axis=1)
        for a in along[length > 20] / length[length > 20, None]:
            offset = points - points[i]
            on_line = np.abs(offset[:, 0] * a[1] - offset[:, 1] * a[0]) < STRAIGHT
            if best is None or on_line.sum() > best.sum():
                best = on_line
    if best is None or best.sum() < 0.6 * len(points):       # round
        best = np.ones(len(points), bool)
    line = points[best] - points[best].mean(0)
    normal = np.linalg.svd(line)[2][1]
    if normal @ ahead < 0:
        normal = -normal
    return math.atan2(normal[1], normal[0])


def find_rim(u, v, depth, K, pulses, image_size=None):
    """The Rim of the container (or the edge) at pixel (u, v) of the RGB image. Raises NoRim.

    The arguments are those of tracking.click_target.locate().
    """
    if depth is None:
        raise NoRim('no current depth image')
    rows, width = depth.shape
    scale_u, scale_v = (1.0, 1.0) if image_size is None else (width / image_size[0], rows / image_size[1])
    K = np.array([[K[0, 0] * scale_u, 0, K[0, 2] * scale_u], [0, K[1, 1] * scale_v, K[1, 2] * scale_v], [0, 0, 1.0]])
    column, row = int(np.clip(round(u * scale_u), HALF, width - 1 - HALF)), int(np.clip(round(v * scale_v), 0, rows - 1))

    values = _measure([column], depth, K, pulses)[..., 0]
    first = _column(column, row, values)
    if first is not None:
        distance = first.distance
    else:
        here = values[0, max(0, row - 9):row + 10]
        if not np.isfinite(here).any():
            raise NoRim('no depth readings here')
        distance = float(np.nanmedian(here))
        on_floor = np.nanmedian(values[1, max(0, row - 9):row + 10]) < LOWEST

    # The other columns
    side = SIDE / distance * K[0, 0]
    columns = np.unique(np.linspace(column - side, column + side, COLUMNS).astype(int))
    columns = columns[(columns >= HALF) & (columns < width - HALF)]
    values = _measure(columns, depth, K, pulses)
    tops = [_column(int(c), row, values[..., i]) for i, c in enumerate(columns)]
    tops = [t for t in tops if t is not None and abs(t.distance - distance) < NEAR]
    same = []
    if tops:
        heights = np.array([t.height for t in tops])
        level = max(heights, key=lambda h: ((np.abs(heights - h) < AGREE).sum(), h))
        same = [t for t in tops if abs(t.height - level) < AGREE]
    # A gap in the rim (a notch, a corner) is bridged, but a click on the floor beside the container is not meant for it
    beside = first is None and on_floor and not (same and same[0].column < column < same[-1].column)
    if len(same) < 3 or beside:
        if first is None:
            raise NoRim('nothing with a rim here')
        same = [first]
        tops = tops or same

    nearest = min(same, key=lambda t: abs(t.column - column))
    direction = _across(np.array([t.point for t in same]))
    into = np.array([math.cos(direction), math.sin(direction)])
    deep = [t for t in same if t.far is not None]
    rim = Rim(height=float(np.median([t.height for t in same])), highest=max(t.height for t in tops),
              point=tuple(float(p) for p in nearest.point), direction=direction, on_inside=nearest.on_inside,
              pixels=tuple((t.column / scale_u, t.row / scale_v) for t in same))
    inwards = lambda t: abs((t.point - nearest.point) @ into)
    rim.line = tuple((float(t.point[0]), float(t.point[1]), t.height) for t in tops if inwards(t) < FRONT)
    # Does the rim end within the columns that were looked at?
    front = [t for t in same if inwards(t) < FRONT / 2]
    left = np.array([-into[1], into[0]])
    if front[0].column > columns[0]:
        rim.ends = float((front[0].point - nearest.point) @ left), None
    if front[-1].column < columns[-1]:
        rim.ends = rim.ends[0], float((nearest.point - front[-1].point) @ left)
    if deep:
        rim.opening = float(np.median([(t.far - t.point) @ into for t in deep]))
        rim.inside = float(np.median([t.inside for t in deep]))
    return rim


def describe(rim):
    """Text for the user."""
    lines = [f'{"Container: rim" if rim.opening else "Edge:"} {rim.height / 10:.1f} cm high, {rim.distance / 10:.0f} cm away']
    if rim.opening:
        lines[0] += f', opening {rim.opening / 10:.0f} cm front to back'
    if rim.highest > rim.height + 2 * AGREE:
        lines.append(f'Beside it something is up to {rim.highest / 10:.0f} cm high (a flap?)')
    return '\n'.join(lines)
