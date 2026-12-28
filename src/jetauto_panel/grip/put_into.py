""""Put into / behind": put the held object over the rim into a container, or behind an edge.

    put_into = PutInto(grip_widget, spot_driver, odometry, looker)
    put_into.start(spot)          # tracking/click_target.py: Spot with its `rim` (grip/container.py)

If the arm does not reach it from here, the robot drives up to the container in one go: first to a place before it, so that it
is square to the rim. While it passes there it looks at the rim again and raises the arm. Then over the rim, down, open and backs off with the arm up, because afterwards
nothing else knows that there is a container. The sequence around it: grip/action.py, PutAction. See
feature_definitions/put_into.md.
"""
import json
import math
import threading
import time

import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.mover import MotionError, Refused
from jetauto_panel.arm.profile import profile
from jetauto_panel.grip.action import PutAction
from jetauto_panel.grip.container import NoRim, Rim, find_rim
from jetauto_panel.grip.planner import Planner
from jetauto_panel.grip.plan import TOO_HIGH, place_to_stand, plan_let_go_here, plan_put_into, reach_of_rim
from jetauto_panel.tracking import menu
from jetauto_panel.tracking import object_tracker as tracking
from jetauto_panel.drive.approach import MAX_DISTANCE

BEFORE = 600.0           # mm before the rim it passes, square to it. There it looks again and raises the arm
NEAREST = 400.0          # ... or here, if it is nearer already
WAITS = 330.0            # mm before the rim: not nearer until the arm is raised
RAISED = 30.0            # servo steps: this near to where it was sent counts as raised. Servo 3 is up to 18 behind up there
RAISING = 0.8            # s after the last command until it has to be there
LOOK_AGAIN = 700.0       # mm: a rim that was nearer when it was clicked is known well enough
OFF = 60.0               # mm the second look may differ from the first
HELD_THINGS = 260.0      # mm from the camera: nearer readings belong to the held object
LOWER = 40.0             # mm: the camera looks this far below the rim, so that the held object does not cover it
BACK = 0.10              # m back at the end, at least
CLEAR = 0.05             # m the gripper ends up before the front rim, after backing off


class PutInto(PutAction):
    NAME = menu.PUT_INTO
    DONE = 'put in'
    NOT_DONE = 'Not put in'

    def __init__(self, *args):
        super().__init__(*args)
        self.planner = Planner()                # the app gives it one with a process of its own
        self.rim = self.seen_from = None        # the rim, and the pose of the robot when it was measured
        self.stand = None                       # mm: as place_to_stand says
        self.note = ''                          # what the user should know at the end
        self.has_driven = False
        self.raised = threading.Event()         # the arm is above the rim, the robot may drive up
        self.other_height = False               # the second look has changed what where_to_stand() found
        self.trouble = None                     # what went wrong while the robot was driving

    def check(self, spot):
        if not isinstance(spot.rim, Rim):
            raise Refused(f'No container and no edge found: {spot.rim}')
        if spot.rim.distance > 1000 * MAX_DISTANCE:
            raise Refused(f'The container is more than {MAX_DISTANCE:.0f} m away')
        self.rim, self.seen_from = spot.rim, self.odometry.pose
        self.note, self.has_driven, self.trouble = '', False, None
        self.other_height = False
        self.raised.clear()

    def place_of(self, spot):
        return (*spot.rim.place(0.0, spot.rim.sidewards()), geo.FLOOR_Z + spot.rim.height - LOWER)

    def reach(self, rim):
        """Text for a click: can the arm do it?"""
        grip = self.grip
        now = grip.mover.read()
        return self.planner.call(reach_of_rim, grip.held, rim, now, grip.config['correction_mm'])

    def rim_now(self):
        """The rim seen from where the robot stands now."""
        return _seen_from(self.rim, self.seen_from, self.odometry.pose)

    def plan(self, target):
        grip = self.grip
        self.say('Planning ...')
        rim, now, correction = self.rim_now(), grip.mover.arm, grip.config['correction_mm']
        self.log_input('plan', rim)
        plan = self.calculate(plan_put_into, grip.held, rim, now, correction)
        return self.calculate(plan_let_go_here, grip.held, rim, now, correction) or plan if plan.problem else plan

    def calculate(self, function, *args):
        """A planning function of grip/plan.py. STOP ends the waiting for it."""
        return self.planner.call(function, *args, check=self.grip.mover.check_stop)

    # ------------------------------------------------------------ driving there

    def before_drive(self, plan, target):
        self.where_to_stand()

    def where_to_stand(self):
        grip = self.grip
        self.log_input('where to stand', self.rim)
        found = self.calculate(place_to_stand, grip.held, self.rim, grip.mover.arm, grip.config['correction_mm'])
        if found is None:
            raise Refused(f'The rim is {self.rim.height / 10:.0f} cm high, {TOO_HIGH}')
        self.stand, self.raised_plan = found

    def log_input(self, what, rim):
        """What the planner gets, so that a slow or failed plan can be calculated again elsewhere."""
        grip, held = self.grip, self.grip.held
        data = {'arm': None if grip.mover.arm is None else [round(float(v), 1) for v in grip.mover.arm],
                'held': {'width': held.grip['width'], 'tilt': held.tilt, 'top': held.top, 'target': held.target,
                         'path': held.path[1:]},
                'rim': {k: v for k, v in vars(rim).items() if k != 'pixels'}}       # last: panel.log cuts long messages
        grip.node.get_logger().info(f'Put into input ({what}): ' + json.dumps(
            data, default=lambda v: v.tolist() if hasattr(v, 'tolist') else str(v)))

    def approach(self, target):
        """The arm is raised in a thread of its own while the robot drives."""
        arm = threading.Thread(target=self.raise_arm, daemon=True)

        def passing():
            if arm.ident is None:
                self.look_again()
                if self.trouble is None:
                    arm.start()

        def setting_off():
            """At once if there is nothing to look at again and the rim is not too near to move the arm."""
            rim = self.rim_now()
            before = rim.point[0] * math.cos(rim.direction) + rim.point[1] * math.sin(rim.direction)
            if self.rim.distance < LOOK_AGAIN and before >= WAITS:
                arm.start()
        self.passing, self.setting_off = passing, setting_off
        try:
            ok, reason = self.look_and_drive(target)
        finally:
            if arm.ident is not None:
                with self.grip.mover.timing.measure('waiting for the arm'):
                    arm.join()
        if self.trouble is not None:
            raise self.trouble
        self.check_drive(ok, reason)
        self.has_driven = True

    def drive(self, target, cancelled):
        rim, pose = self.rim_now(), self.odometry.pose
        x, y = rim.place(0.0, rim.sidewards())
        far = x * math.cos(rim.direction) + y * math.sin(rim.direction)          # how far the robot is before it
        # The lidar does not see low containers
        deep = np.arange(0.0, (rim.opening or 0.0) + 1, 50.0)
        c, s = math.cos(rim.direction), math.sin(rim.direction)
        known = [_metres((px + c * d, py + s * d), pose) for px, py, _ in rim.line for d in deep]

        def goal():
            rim, pose = self.rim_now(), self.odometry.pose
            up = self.raised.is_set()
            place = rim.place(-(self.stand if up else max(WAITS, self.stand)), rim.sidewards())
            return _metres(place, pose), pose.yaw + rim.direction, rim.place(0.0, rim.sidewards())[0] / 1000.0 - 0.05, not up
        self.setting_off()
        via = _metres(rim.place(-min(BEFORE, max(NEAREST, far)), rim.sidewards()), pose)
        return self.driver.drive_up(via, goal, self.passing, known, lambda: cancelled() or self.trouble is not None, self.say)

    def raise_arm(self):
        """To where it will be above the opening."""
        grip, mover = self.grip, self.grip.mover
        try:
            self.looker.stop(self.SEEN)
            grip.joints.pause()                 # the looker has given the sliders back
            mover.started = False
            mover.start()
            if self.other_height:
                self.where_to_stand()
            # Measured, not only sent: with a servo that did not move, the robot has pushed the gripper into the container
            for _ in range(2):
                grip.travel(self.raised_plan.path[0], self.raised_plan.grip['width'], settle=False)
                behind = mover.behind(RAISED, RAISING)
                if not behind:
                    self.raised.set()
                    return
                grip.node.get_logger().warning(f'The arm is not raised: {behind}')
                mover.start()                   # from where it really is
            raise MotionError(f'Not put in: the arm does not get up, {behind}. The robot has not driven up to the container')
        except Exception as e:
            self.trouble = e

    def look_again(self):
        """Measures the rim while the robot passes. If the held object hides it, the first measurement counts."""
        odometry, expected = self.odometry, self.rim_now()
        if self.rim.distance < LOOK_AGAIN or odometry.K is None:
            return
        try:
            # The robot drives: first where it is, else the rim is too far away by what it drives until the image is there
            now, then = odometry.pose, self.pose_at_image()
            depth, pulses = odometry.depth_source(), odometry.pulses
            if depth is None or pulses is None:
                raise NoRim('no current depth image')
            point = (*expected.place(0.0, expected.sidewards()), geo.FLOOR_Z + expected.height)
            pixel = geo.project(point, pulses, odometry.K)
            image = getattr(odometry, 'image', None)
            size = (depth.shape[1], depth.shape[0]) if image is None else (image.shape[1], image.shape[0])
            if not tracking.inside(pixel, size):
                raise NoRim('it is out of the image')
            seen = find_rim(*pixel, np.where(depth < HELD_THINGS, 0, depth), odometry.K, pulses, image_size=size)
        except NoRim as e:
            self.note = f' (the second look did not find the rim: {e}. The first measurement was used)'
            return
        seen = _seen_from(seen, then, now)
        c, s = math.cos(expected.direction), math.sin(expected.direction)
        nearer = (seen.point[0] - point[0]) * c + (seen.point[1] - point[1]) * s
        higher = seen.height - expected.height
        if abs(nearer) > OFF or abs(higher) > OFF:
            self.trouble = Refused(
                f'Not put in: from nearby the rim is {abs(nearer) / 10:.0f} cm {"further away" if nearer > 0 else "nearer"} '
                f'and {seen.height / 10:.0f} instead of {expected.height / 10:.0f} cm high. Click on it again')
            return
        # Only how far away it is: along the rim both measurements see the same
        seen.point = expected.place(nearer, 0.0)
        self.rim, self.seen_from = expected.corrected(seen), now
        self.other_height = abs(higher) > 5

    def pose_at_image(self):
        """Where the robot was when the newest depth image was taken."""
        pose, twist = self.odometry.pose, getattr(self.odometry, 'twist', None)
        if twist is None:
            return pose
        age = min(0.5, self.odometry.depth_age())
        x, y, _ = tracking.base_to_odom((-twist[0] * age, -twist[1] * age, 0.0), pose)
        return tracking.OdomPose(x, y, pose.yaw - twist[2] * age)

    # ------------------------------------------------------------ over the rim

    def release(self, plan):
        """Without waiting for the arm to stand still: the clearance is large enough for what it lags behind."""
        grip, mover = self.grip, self.grip.mover
        grip.hovering = None
        start = np.array(mover.arm, float)
        self.say('Putting it in ...' if plan.reaches_middle else 'Putting it in, not in the middle: the arm does not reach further ...')
        with mover.timing.measure('over the rim'):
            self.move([*plan.way, plan.path[1]], plan)
            self.arrive()
            grip.release()
            self.move([plan.path[0]], plan)
        # The arm stays up there. The robot backs off until the gripper is out over the front rim: whatever moves the
        # arm next does not know that there is a container
        with mover.timing.measure('backing off'):
            ok, reason = self.driver.straight(-max(BACK, plan.inwards / 1000.0 + CLEAR), mover.stop_event.is_set,
                                              self.say, quick=True)
        mover.check_stop()
        if not ok:
            if self.has_driven:
                self.note += f' (did not back off: {reason}. The arm is still above it)'
            else:                                                       # the way it came is known to be free
                self.move([*reversed(plan.way[:-1]), start], plan)
                self.note += f' (did not back off: {reason})'
        grip.say('Put in.')

    def arrive(self, seconds=0.6):
        """Until the arm is down, or does not come further."""
        mover, end, at = self.grip.mover, time.monotonic() + seconds, None
        while time.monotonic() < end:
            mover.check_stop()
            before, at = at, mover.read()
            if np.abs(at - mover.arm).max() <= self.grip.LOW_OFF or before is not None and np.abs(at - before).max() < 1:
                return

    def move(self, way, plan):
        """In one go if the rounded corners are free, else with a stop at each."""
        mover = self.grip.mover
        points = profile([mover.arm, *way], mover.FREE, mover.PERIOD)
        if len(way) == 1 or all(plan.free(p.q) for p in points[len(points) // 8:]):       # it may start close to it
            mover.move_path(way)
        else:
            for q in way:
                mover.move(q)

    def work(self, target):
        super().work(target)
        if self.note:
            self.say(self.DONE + self.note)


def _metres(point, pose):
    """(x, y) of base_link (mm) in the odom frame, in metres."""
    return tuple(v / 1000.0 for v in tracking.base_to_odom((*point, 0.0), pose)[:2])


def _seen_from(rim, then, now):
    """A rim measured at the pose `then`, seen from the pose `now`."""
    x, y, _ = tracking.odom_to_base((then.x, then.y, 0.0), now)
    return rim.moved(then.yaw - now.yaw, (x, y))
