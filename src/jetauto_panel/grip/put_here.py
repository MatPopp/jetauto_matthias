""""Put down here": drive to a spot on the floor and set the held object down there.

    put_here = PutHere(grip_widget, spot_driver, odometry, looker)
    put_here.start(spot)          # tracking/click_target.py: Spot, seen from where the robot stands now

The spot must be on the floor. Its place is kept in the odom frame. The object is turned relative to the robot as it was
when gripped, or as the field "Put down at angle" says. How it gets there: grip/action.py, PutAction.
"""
import math

import numpy as np

from jetauto_panel.arm.mover import Refused
from jetauto_panel.drive.approach import MAX_DISTANCE
from jetauto_panel.grip.action import PutAction
from jetauto_panel.grip.plan import plan_place
from jetauto_panel.tracking import click_target, menu

ON_FLOOR = 35.0          # mm the depth reading of the spot may be above the floor


def check_spot(spot, floor_z):
    """Raises Refused if an object cannot be put down at this spot."""
    if spot.source == click_target.NONE or spot.point is None:
        raise Refused('That is not a place on the floor')
    if spot.source == click_target.DEPTH and spot.point[2] > floor_z + ON_FLOOR:
        raise Refused(f'The spot is {(spot.point[2] - floor_z) / 10:.0f} cm above the floor: only the floor works')
    if math.hypot(spot.point[0], spot.point[1]) > 1000 * MAX_DISTANCE:
        raise Refused(f'The spot is more than {MAX_DISTANCE:.0f} m away')


class PutHere(PutAction):
    NAME = menu.PUT_HERE
    DONE = 'put down at the spot'

    def check(self, spot):
        check_spot(spot, self.grip.floor_z())

    def plan(self, target):
        grip = self.grip
        point = target.in_base(self.odometry.pose)
        angle = grip.put_angle.value
        return plan_place(grip.held, np.array(point[:2]), grip.config['correction_mm'],
                          closing_deg=None if angle is None else angle % 180, wrist=grip.mover.arm[4])
