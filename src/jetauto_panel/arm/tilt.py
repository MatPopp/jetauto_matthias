"""The way the arm goes when the camera is tilted with the mouse. Only calculation.

One way from "looking back, upside down" over "straight up" down to "the gripper on the floor", through four poses:

    back     195          over its head: the camera looks backwards and a bit down, the picture is upside down
    up        90          the arm upright, the wrist tipped up
    level      0          the arm upright, the camera straight ahead: the least load for servo 2
    floor    -87          the gripper points straight down, the open fingertips touch the floor REACH in front

Between them the servos 2, 3, 4 move linearly, and the camera tilt with them. Servo 1 (turning) and 5 (wrist) are free.
Near the floor servo 2 has to carry the arm far out: there is no way to the floor without it.
"""
import math

import numpy as np

from jetauto_panel.arm import geometry as geo

REACH = 197.0                        # mm, fingertips in front of the middle of the robot. At 200 the arm does not get down with the gripper open
CLEARANCE = 2.0                      # mm above the floor
LEVEL = (500.0, 350.0, 260.0)        # servos 2, 3, 4
UP = (500.0, 500.0, 485.0)
BACK = (500.0, 690.0, 730.0)         # the camera stays 7 cm above the screen and lidar behind the arm
OPENINGS = (0.0, 15.0, 30.0, 45.0, 57.4)     # mm: the fingertips move forward while closing


def _angle(pulses):
    d = geo.camera_pose([500, pulses[1], pulses[2], pulses[3], 500])[:3, 2]
    return math.degrees(math.atan2(d[2], d[0]))


_UPRIGHT = _angle((500,) * 5)


def elevation(pulses):
    """Where the camera looks: 0 = level, -90 = down, 90 = up, 180 = backwards (upside down)."""
    angle = _angle(pulses)
    # the joints add up, that says which turn the angle is in: without it, 190 would read as -170
    about = _UPRIGHT + geo.DEG_PER_PULSE * (sum(pulses[1:4]) - 1500)
    return angle + 360 * round((about - angle) / 360)


def lowest_point(pulses):
    return min(geo.camera_pose(pulses)[2, 3], geo.gripper_pose(pulses)[2, 3])


def allowed(new, old, opening, floor_z=geo.FLOOR_Z):
    """A pose that touches nothing. From a pose that already does (by the model), only movements upwards."""
    reach = float(geo.tip_offset(opening)[0])
    floor = min(geo.FLOOR_Z, floor_z)        # the user's correction may put the floor lower in the model
    if geo.collision(new, tip_reach=reach, floor_z=floor, floor_margin=1.0) is None:
        return True
    return geo.collision(old, tip_reach=reach, floor_z=floor, floor_margin=1.0) is not None \
        and lowest_point(new) >= lowest_point(old) - 0.01


class Way:
    """pose(elevation, opening of the gripper) -> servos 2, 3, 4."""

    def __init__(self, floor_z=geo.FLOOR_Z):
        self.floor_z = floor_z
        floors, seed = [], (500, 160, 300, 290, 500)
        for opening in OPENINGS:
            q = geo.solve((REACH, 0, floor_z + CLEARANCE), (0, 1, 0), 0, opening, seed)
            if q is None:
                raise ValueError(f'The arm cannot reach the floor at {floor_z:.0f} mm')
            floors.append(q[1:4])
            seed = q
        self.floors = np.array(floors)
        self.lowest = elevation([500, *self.floors[-1], 500])
        self.heights = (self.lowest, *(elevation([500, *p, 500]) for p in (LEVEL, UP, BACK)))
        self.highest = self.heights[-1]

    def pose(self, degrees, opening):
        floor = [np.interp(opening, OPENINGS, self.floors[:, i]) for i in range(3)]
        keys = np.array((floor, LEVEL, UP, BACK))
        return np.array([np.interp(degrees, self.heights, keys[:, i]) for i in range(3)])
