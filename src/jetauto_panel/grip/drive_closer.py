"""What "Grip" and "Grip Object" do if the arm cannot reach the object from here, or it is too far beside where gripping
works best: drive there and look again.

    grip_widget.drive_closer = DriveCloser(grip_widget, spot_driver, follower)

The robot drives until the object is where the camera looks in the imaging position (drive/spot_driver.py, around
obstacles), or backs off if it is too near. Then a new image is taken and the same object is planned again. This is
tried once. If the robot cannot move but the arm reaches the object, it is gripped from here. It runs inside the grip action:
STOP ends it, a touched joystick too.
"""
import math
import time

from jetauto_panel.arm.mover import Refused
from jetauto_panel.drive import navigate
from jetauto_panel.drive.approach import GOAL
from jetauto_panel.grip.action import Action
from jetauto_panel.grip.grip_object import object_at
from jetauto_panel.tracking import object_tracker as tracking

BESIDE = 35.0            # mm from the best place to grip: farther beside it gripping is unreliable (missed at 46)
TOO_NEAR = 0.02          # m nearer than the imaging spot: back off first


def beside(plan):
    """How far the grip is from where gripping works best, mm."""
    return math.hypot(plan.top[0] - 1000 * GOAL[0], plan.top[1] - 1000 * GOAL[1])


class DriveCloser(Action):
    NOT_DONE = 'Not gripped'

    def __init__(self, grip_widget, driver, follower):
        super().__init__(follower, grip_widget)
        self.driver, self.follower = driver, follower

    def wanted(self, plan):
        return bool(plan.problem) or beside(plan) > BESIDE

    def __call__(self, plan):
        """The plan for the same object after driving there. Raises Refused with the reason if there is none."""
        grip = self.grip
        self.taken_over = False
        if self.follower.pose is None or self.follower.K is None:
            if not plan.problem:
                return plan
            raise Refused(f'The arm cannot reach it from here ({plan.problem}) and there is no odometry to drive')
        target = tracking.Target(plan.top, self.follower.pose)
        grip.say('Out of reach: driving closer ...' if plan.problem else
                 f'{beside(plan) / 10:.0f} cm beside the best place to grip: moving there ...')
        if not grip.arm_waits_near_imaging():
            grip.go_imaging()
        try:
            self.after_drive(*self.drive(target))
        except Refused as e:
            if plan.problem or self.taken_over:
                raise
            grip.node.get_logger().info(f'Grip: {e}. Gripping from here')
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
        """Returns (arrived, reason)."""
        cancelled = self.grip.mover.stop_event.is_set
        point = target.in_base(self.follower.pose)
        near = navigate.STAND - math.hypot(point[0], point[1]) / 1000.0
        if near > TOO_NEAR:
            ok, reason = self.driver.straight(-near, cancelled, self.grip.say)
            if not ok:
                return ok, reason
        return self.driver.drive(target.metres, cancelled, self.grip.say, object_there=True)
