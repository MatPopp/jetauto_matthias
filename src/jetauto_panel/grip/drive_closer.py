"""What "Grip" and "Grip Object" do if the arm cannot reach the object from here: drive there and look again.

    grip_widget.drive_closer = DriveCloser(grip_widget, spot_driver, follower)

The robot drives until the object is where the camera looks in the imaging position (drive/spot_driver.py, around
obstacles), or backs off if it is too near. Then a new image is taken and the same object is planned again. This is
tried once. It runs inside the grip action: STOP ends it, a touched joystick too.
"""
import math
import time

import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.mover import Refused
from jetauto_panel.drive import navigate
from jetauto_panel.grip.action import Action
from jetauto_panel.grip.grip_object import object_at
from jetauto_panel.tracking import object_tracker as tracking

TOO_NEAR = 0.02          # m nearer than the imaging spot: back off first


class DriveCloser(Action):
    def __init__(self, grip_widget, driver, follower):
        super().__init__(follower)
        self.grip, self.driver, self.follower = grip_widget, driver, follower

    def __call__(self, plan):
        """The plan for the same object after driving there. Raises Refused with the reason if there is none."""
        grip = self.grip
        if self.follower.pose is None or self.follower.K is None:
            raise Refused(f'The arm cannot reach it from here ({plan.problem}) and there is no odometry to drive')
        target = tracking.Target(plan.top, self.follower.pose)
        grip.say('Out of reach: driving closer ...')
        if not grip.arm_waits_near_imaging():
            grip.go_imaging()
        self.drive(target)
        grip.mover.check_stop()
        self.arrived_at = time.monotonic()
        self.wait_until_still()
        grip.find_grips()
        if not grip.plans:
            raise Refused('Drove closer, but no object was found in the image')
        index = object_at(grip, self.follower, target.in_base(self.follower.pose))
        grip.select.value = index
        plan = grip.plans[index]
        if plan.problem:
            raise Refused(f'Drove closer, but the arm still cannot reach it: {plan.problem}')
        return plan

    def drive(self, target):
        cancelled = self.grip.mover.stop_event.is_set
        point = target.in_base(self.follower.pose)
        near = navigate.STAND - math.hypot(point[0], point[1]) / 1000.0
        ok, reason = True, ''
        if near > TOO_NEAR:
            ok, reason = self.driver.back(near, cancelled, self.grip.say)
        if ok:
            spot = (target.point[0] / 1000.0, target.point[1] / 1000.0)
            ok, reason = self.driver.drive(spot, cancelled, self.grip.say, object_there=True)
        if not ok:
            self.grip.mover.check_stop()
            raise Refused(f'Not gripped, the drive ended: {reason}')
