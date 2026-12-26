#!/usr/bin/env python3
# encoding: utf-8
"""Where is the spot of the camera image that was clicked? (No ROS and no robot motion in here.)

From a pixel of the RGB image, the depth image and the servo positions at that moment, this calculates the spot in
the robot's frame `base_link` (mm, x forward, y left, z up, the floor at z = -25, see arm/geometry.py):

    spot = locate(u, v, depth_mm, K, servo_pulses)
    print(describe(spot))

The depth image is aligned with the RGB image. If there is no depth reading at the pixel, the spot is *guessed*:
it is taken where the line of sight meets the floor.
"""
import math
from dataclasses import dataclass

import numpy as np

from jetauto_panel.arm import geometry as geo

DEPTH, FLOOR, NONE = 'depth', 'floor', 'none'


@dataclass
class Spot:
    pixel: tuple                      # (u, v) in the RGB image
    source: str                       # DEPTH, FLOOR (a guess) or NONE (the line of sight does not meet the floor)
    point: tuple = None               # (x, y, z) in base_link, mm; None for NONE
    depth: float = None               # mm along the viewing direction, DEPTH only
    spread: float = None              # mm, half of the range the middle 80 % of the readings are in around a
                                      # sloping plane (a slope alone is no spread), DEPTH only
    readings: int = 0                 # depth readings used / in the window
    window_size: int = 0
    rim: object = None                # grip/container.py: Rim, or the NoRim that says why there is none; only if asked for
    camera_height: float = None       # mm above the floor, of the camera: tells how far the floor can be seen

    @property
    def forward(self):
        return self.point[0]

    @property
    def left(self):
        return self.point[1]

    @property
    def ground_distance(self):
        """From the middle of the robot, along the floor."""
        return math.hypot(self.point[0], self.point[1])

    @property
    def bearing(self):
        """Degrees from straight ahead, positive = to the left."""
        return math.degrees(math.atan2(self.point[1], self.point[0]))

    @property
    def height(self):
        """mm above the floor."""
        return self.point[2] - geo.FLOOR_Z

    @property
    def edge(self):
        """The readings differ a lot: probably at the edge of an object, the value may belong to either side."""
        return self.source == DEPTH and self.spread > max(6.0, 0.02 * self.depth)


def locate(u, v, depth, K, pulses, window=7, min_share=0.3, image_size=None):
    """The spot at pixel (u, v) of the RGB image.

    depth: depth image in mm (0 = no reading), any size that shows the same view as the RGB image.
    K: camera matrix of the RGB image, (u, v) in pixels of that image. pulses: servos 1 - 5 at that moment.
    window: size of the square of pixels whose median is the depth. min_share: at least this share of them
    must have a reading, otherwise the depth is not believed.
    image_size: (width, height) of the RGB image, if the depth image is of another size.
    """
    origin = geo.camera_to_base((0.0, 0.0, 0.0), pulses)
    spot = Spot((float(u), float(v)), NONE, window_size=window * window, camera_height=origin[2] - geo.FLOOR_Z)

    if depth is not None:
        width, height = image_size or (depth.shape[1], depth.shape[0])
        du, dv = int(round(u * depth.shape[1] / width)), int(round(v * depth.shape[0] / height))
        half = window // 2
        area = depth[max(0, dv - half):dv + half + 1, max(0, du - half):du + half + 1]
        rows, cols = np.nonzero(area > 0)
        readings = area[rows, cols].astype(float)
        spot.readings = int(readings.size)
        if readings.size and readings.size >= min_share * window * window:
            z = float(np.median(readings))
            spot.source, spot.depth = DEPTH, z
            deviation = readings
            if readings.size >= 8:
                # A flat floor seen at a shallow angle is sloped in the image, that is not what to warn about
                plane = np.c_[np.ones(readings.size), cols - cols.mean(), rows - rows.mean()]
                deviation = readings - plane @ np.linalg.lstsq(plane, readings, rcond=None)[0]
            spot.spread = float((np.percentile(deviation, 90) - np.percentile(deviation, 10)) / 2)
            spot.point = tuple(geo.camera_to_base(geo.unproject(u, v, z, K), pulses))
            return spot

    # no reading: where does the line of sight meet the floor?
    direction = geo.camera_to_base(geo.unproject(u, v, 1.0, K), pulses) - origin
    if direction[2] < -1e-3:
        reach = (geo.FLOOR_Z - origin[2]) / direction[2]
        spot.source, spot.point = FLOOR, tuple(origin + direction * reach)
    return spot


def describe(spot, moving=False):
    """Text for the user."""
    u, v = spot.pixel
    lines = [f'Spot at pixel x = {u:.0f}, y = {v:.0f}']
    if spot.source == NONE:
        lines.append('No position: no depth reading here, and the line of sight does not meet the floor '
                     '(it points to the horizon or above).')
    else:
        side = 'left' if spot.left >= 0 else 'right'
        lines.append(f'{abs(spot.forward) / 10:.1f} cm {"forward" if spot.forward >= 0 else "back"}, '
                     f'{abs(spot.left) / 10:.1f} cm {side} of the robot center')
        bearing = 'straight ahead' if abs(spot.bearing) < 0.5 else \
            f'{abs(spot.bearing):.0f}° to the {"left" if spot.bearing > 0 else "right"}'
        lines.append(f'Distance {spot.ground_distance / 10:.1f} cm along the floor, {bearing}')
        lines.append(f'Height {spot.height:.0f} mm above the floor')
        if spot.source == DEPTH:
            lines.append(f'From depth: {spot.depth:.0f} mm from the camera, {spot.readings} of {spot.window_size} '
                         f'pixels had a reading, ±{spot.spread:.0f} mm')
            if spot.edge:
                lines.append('Careful: the readings differ a lot here, probably an edge. The value may belong to '
                             'the object or to what is behind it.')
        else:
            lines.append('GUESS: no depth reading here. The spot is assumed to lie on the floor, '
                         'the height is not measured.')
    if moving:
        lines.append('Careful: the arm was moving, the position may be wrong. Click again when it stands still.')
    return '\n'.join(lines)


def label(spot):
    """Short text for the crosshair."""
    if spot.source == NONE:
        return '?'
    return f'{spot.ground_distance / 10:.0f} cm' + ('' if spot.source == DEPTH else ' (guess)')
