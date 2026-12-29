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
from jetauto_panel.arm.mover import MotionError, Refused, Stopped
from jetauto_panel.grip.action import PutAction
from jetauto_panel.grip.container import NoRim, Rim, find_rim
from jetauto_panel.grip.planner import Planner
from jetauto_panel.grip.plan import TOO_HIGH, place_to_stand, plan_put_into, plan_release, reach_of_rim
from jetauto_panel.tracking import menu
from jetauto_panel.tracking import object_tracker as tracking
from jetauto_panel.drive.approach import MAX_DISTANCE
from jetauto_panel.drive.takeover import JOYSTICK

BEFORE = 600.0           # mm before the rim it passes, square to it. There it looks again and raises the arm
NEAREST = 400.0          # ... or here, if it is nearer already
WAITS = 330.0            # mm before the rim: not nearer until the arm is raised
STOPS = 20.0             # mm: so much before the place where it is sent the robot stops (14 - 24 in the eighth run)
RAISED = 30.0            # servo steps: this near to where it was sent counts as raised. Servo 3 is up to 18 behind up there
RAISING = 0.8            # s after the last command until it has to be there
LOOK_AGAIN = 700.0       # mm: a rim that was nearer when it was clicked is known well enough
OFF = 60.0               # mm the second look may differ from the first
TOO_FAR = 380.0          # mm: the arm never gets over a rim farther away than 320 mm (tests/test_put_into.py)
HELD_THINGS = 260.0      # mm from the camera: nearer readings belong to the held object
LOWER = 40.0             # mm: the camera looks this far below the rim, so that the held object does not cover it
BACK = 0.10              # m back at the end, at least
CLEAR = 0.05             # m the gripper ends up before the front rim, after backing off
# From the map's container into it in one go, on_the_way():
SAME = 30.0, 15.0, math.radians(4)        # mm, mm, rad: two measurements of the rim while driving agree (place, height, direction)
FROM_MAP = 150.0         # mm the rim may be from where the map says
PATIENCE = 1.5           # s it stands before the container without having measured the rim
AT_ONCE = 0.30, 0.50     # m, rad from the place before the container: from there on a rim that is known counts, without an image
FOLLOWS = 0.3            # share of what the lidar sees it beside its place, at every step of the last bit. 1 would follow its noise
RISES = 0.40, 0.60       # m, rad: the arm is not raised farther away, it reaches far out before the robot then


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
        self.measured = threading.Event()       # on_the_way(): the rim has been seen
        self.owes = None                        # (m, OdomPose): it still has to back off so far from there. The caller does that
        self.obstacles = tuple                  # (): places (n, 2) in odom it must not drive over, from the map
        self.aim = None                         # (x, y) in odom, m: it goes in straight ahead of there, where the way is free
        self.leaves_backing_off = False         # the caller goes on with a drive, which begins with backing off
        self.plan_ahead = None                  # GripPlan, made while it drives the last bit
        self.letting_go = lambda back: None     # called when the arm goes down: the robot will back off so far (m) then

    def check(self, spot):
        if not isinstance(spot.rim, Rim):
            raise Refused(f'No container and no edge found: {spot.rim}')
        if spot.rim.distance > 1000 * MAX_DISTANCE:
            raise Refused(f'The container is more than {MAX_DISTANCE:.0f} m away')
        self.rim, self.seen_from = spot.rim, self.odometry.pose
        if self.aim is not None:                # not where it was clicked: things may lie before that
            aim = tracking.odom_to_base((1000.0 * self.aim[0], 1000.0 * self.aim[1], 0.0), self.seen_from)
            self.rim = spot.rim.beside(spot.rim.seen_at(aim[:2])[1])
        self.note, self.has_driven, self.trouble = '', False, None
        self.other_height, self.plan_ahead = False, None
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

    def from_here(self, rim, then):
        """A rim measured at the pose `then`."""
        return _seen_from(rim, then, self.odometry.pose)

    def from_pose(self, pose):
        """The rim seen from another pose of the robot."""
        return _seen_from(self.rim, self.seen_from, pose)

    def plan(self, target):
        grip = self.grip
        self.say('Planning ...')
        rim, now, correction = self.rim_now(), grip.mover.arm, grip.config['correction_mm']
        self.log_input('plan', rim)
        ahead, mover = self.plan_ahead, grip.mover
        plan = self.calculate(plan_release, grip.held, rim, now, correction, ahead, mover.FREE, mover.PERIOD)
        if ahead is not None:
            used = not plan.problem and not ahead.problem and np.array_equal(plan.path, ahead.path)
            grip.node.get_logger().info(f'Put into: the plan made on the way {"fits" if used else "does not fit, a new one"}')
        return plan

    def think_ahead(self):
        """The arm is raised, the robot drives the last bit: already plans the rest for where it will stand."""
        grip = self.grip
        self.plan_ahead = self.calculate(plan_put_into, grip.held, self.rim.ahead(self.stand), grip.mover.arm, grip.config['correction_mm'])

    def calculate(self, function, *args):
        """A planning function of grip/plan.py. STOP ends the waiting for it."""
        return self.planner.call(function, *args, check=self.grip.mover.check_stop)

    # ------------------------------------------------------------ driving there

    def surely_too_far(self, target):
        rim = self.rim_now()                    # where the object goes in, that may be far beside the click
        return math.hypot(*rim.place(0.0, rim.sidewards())) > TOO_FAR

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
                'held': {'width': held.grip['width'], 'length': held.grip.get('length'), 'tilt': held.tilt, 'top': held.top, 'target': held.target,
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
            place = rim.place(-(self.stand - STOPS if up else max(WAITS, self.stand)), rim.sidewards())
            return _metres(place, pose), pose.yaw + rim.direction, rim.place(0.0, rim.sidewards())[0] / 1000.0 - 0.05, not up
        self.setting_off()
        via = _metres(rim.place(-min(BEFORE, max(NEAREST, far)), rim.sidewards()), pose)
        return self.driver.drive_up(via, goal, self.passing, known, lambda: cancelled() or self.trouble is not None, self.say,
                                    always=self.obstacles())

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
            self.get_up()
            self.think_ahead()
        except Exception as e:
            self.trouble = e

    def get_up(self):
        """Measured, not only sent: with a servo that did not move, the robot has pushed the gripper into the container."""
        grip, mover = self.grip, self.grip.mover
        for _ in range(2):
            grip.travel(self.raised_plan.path[0], self.raised_plan.grip['width'], settle=False)
            behind = mover.behind(RAISED, RAISING)
            if not behind:
                self.raised.set()
                return
            grip.node.get_logger().warning(f'The arm is not raised: {behind}')
            mover.start()                       # from where it really is
        raise MotionError(f'Not put in: the arm does not get up, {behind}. The robot has not driven up to the container')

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

    # ------------------------------------------------------------ in one go

    def on_the_way(self, rim, place, arm, find, always, square=False, known=None):
        """As an action of the arm: drives to `place` while the arm points the camera at the container, measures the rim on the
        way, raises the arm, drives up and puts it in, all without stopping. Returns False if the rim was not seen: the robot then
        stands at the place. rim: as the map has it, seen from here. place() -> (x, y, yaw) in odom. arm: servos 1 - 5.
        find() -> (Rim, OdomPose of the robot at that moment) in a new depth image, or None. always(): obstacles, (n, 2) in odom.
        square: the container is a box, its direction in the map can be trusted. known: its height was measured before, so it need not
        be seen again. known(rim, pose) -> the same rim where the lidar sees its wall now, or None if it does not."""
        grip, mover, odometry = self.grip, self.grip.mover, self.odometry
        self.last_text, self.taken_over, self.note, self.trouble = '', False, '', None
        self.other_height, self.has_driven, self.owes = False, True, None
        self.agreed = self.gave_up = False               # two images show the same rim
        self.unseen = []                        # why the rim was not measured, for the log
        self.raised.clear()
        self.measured.clear()
        mover.start()
        if not grip.is_holding():
            raise Refused(f'Nothing to put down: {grip.empty_reason}')
        self.rim, self.seen_from = rim, odometry.pose
        self.arm_there, self.at_place, self.enough, self.plan_ahead = None, None, False, None
        self.place, self.first_place, self.rises = place, place(), False
        arm_thread = threading.Thread(target=self.measure_and_raise, args=(np.array(arm, float), find, square, known), daemon=True)

        def goal():
            if not self.measured.is_set():
                x, y, yaw = place()
                return (x, y), yaw, None, True
            if known is not None:
                self.follow(known)
            rim, pose = self.rim_now(), odometry.pose
            up = self.raised.is_set()
            to = rim.place(-(self.stand - STOPS if up else max(WAITS, self.stand)), rim.sidewards())
            return _metres(to, pose), pose.yaw + rim.direction, rim.place(0.0, rim.sidewards())[0] / 1000.0 - 0.05, not up

        def passing():
            self.at_place = time.monotonic()

        def cancelled():
            if mover.stop_event.is_set() or self.trouble is not None:
                return True
            if not self.agreed and self.at_place and self.arm_there:
                self.gave_up = self.enough = time.monotonic() > max(self.at_place, self.arm_there) + PATIENCE
            return self.gave_up
        # what the lidar does not see of the container itself: until it stands before it
        pose = odometry.pose
        body = [_metres((x + d * math.cos(rim.direction), y + d * math.sin(rim.direction)), pose)
                for x, y, _ in rim.line for d in np.arange(0.0, (rim.opening or 0.0) + 1, 50.0)]
        arm_thread.start()
        try:
            with mover.timing.measure('driving'):
                ok, reason = self.driver.drive_up(place()[:2], goal, passing, body, cancelled, self.say, always(), quick=True)
        finally:
            self.enough = True
            with mover.timing.measure('waiting for the arm'):
                arm_thread.join()
        mover.check_stop()
        if self.trouble is not None:
            raise self.trouble
        if not ok and reason == JOYSTICK:
            self.check_drive(ok, reason)
        if not self.measured.is_set() or self.gave_up or not ok and not self.rises:
            self.unseen.append(f'the drive ended: {reason}')
            return False
        self.check_drive(ok, reason)
        mover.started = False
        mover.start()
        self.release(self.plan_now())
        self.say(self.DONE + self.note)
        return True

    def stands_since(self, then):
        """It stands at the place, and did when the image was taken: one is enough then, as for a look standing still."""
        now, twist = self.odometry.pose, getattr(self.odometry, 'twist', None)
        return bool(self.at_place) and twist is not None and max(abs(twist[0]), abs(twist[1])) < 3.0 and abs(twist[2]) < 0.02 and \
            math.dist((now.x, now.y), (then.x, then.y)) < 5.0 and abs(now.yaw - then.yaw) < 0.01

    def expected(self, then, map_rim, start):
        """The rim as the map has it now, seen from the pose `then`: the place before it moves as the mark does."""
        x, y, _ = self.place()
        moved = tracking.OdomPose(start.x + 1000.0 * (x - self.first_place[0]), start.y + 1000.0 * (y - self.first_place[1]), start.yaw)
        return _seen_from(map_rim, moved, then)

    def follow(self, known):
        """The rim to where the lidar sees its wall, while the robot drives up to it. With one image taken while it still turned, the robot ran
        1 cm into the box in the simulation."""
        there = known(self.rim, self.seen_from)
        if there is not None:
            self.rim = self.rim.moved(shift=tuple(FOLLOWS * (a - b) for a, b in zip(there.point, self.rim.point)))

    def is_near(self, distance, angle):
        """To the place before the container, nearly facing it."""
        (x, y, yaw), pose = self.place(), self.odometry.pose
        return math.dist((x, y), (pose.x / 1000.0, pose.y / 1000.0)) < distance and abs(math.remainder(yaw - pose.yaw, math.tau)) < angle

    def measure_and_raise(self, arm, find, square, known):
        """While the robot drives."""
        grip, mover, map_rim, start = self.grip, self.grip.mover, self.rim, self.seen_from
        try:
            found = [None]
            planning = threading.Thread(target=self.prepare, args=(map_rim, arm, found), daemon=True)
            planning.start()
            grip.travel(arm, geo.pulse_to_opening(mover.gripper), exact=False)
            self.arm_there, before = time.monotonic(), None
            while not self.enough:
                mover.check_stop()
                if known is not None and self.is_near(*AT_ONCE):
                    then = self.odometry.pose
                    expected = self.expected(then, map_rim, start)
                    rim = known(expected, then)
                    if rim is not None:
                        self.unseen.append('by the lidar')
                        break
                seen = find()
                if seen is None:
                    mover.wait(0.03)
                    continue
                rim, then = seen
                expected = self.expected(then, map_rim, start)
                if self.agree(rim, expected, FROM_MAP, math.inf, math.radians(7 if square else 60)):
                    if self.stands_since(then) or \
                            before is not None and self.agree(rim, _seen_from(before[0], before[1], then), *SAME):
                        break
                    self.unseen.append('the first good image' if before is None else 'two images differ')
                    before = seen
                else:
                    self.unseen.append(f'not where the map has it: {rim.point}, {rim.direction:.2f} instead of {expected.point}, '
                                       f'{expected.direction:.2f}')
                    before = None
            else:
                return
            self.agreed = True
            if self.enough:                     # too late, the robot has already given up
                return
            grip.node.get_logger().info(
                'Put into, rim on the way: {:.0f} mm ahead, {:.0f} to the left, {:.2f} rad, {:.0f} high, opening {}; '
                'in the map {:.0f}, {:.0f}, {:.2f} rad, {:.0f} high'.format(*rim.point[:2], rim.direction, rim.height, rim.opening,
                                                                          *expected.point[:2], expected.direction, map_rim.height))
            self.rim, self.seen_from = rim, then
            planning.join()
            if found[0] is None or abs(rim.height - map_rim.height) > 10:
                self.prepare(rim, arm, found)
            if found[0] is None:
                raise Refused(f'The rim is {rim.height / 10:.0f} cm high, {TOO_HIGH}')
            self.stand, self.raised_plan = found[0]
            self.measured.set()
            while not self.is_near(*RISES) and self.at_place is None:
                if self.enough:                 # the drive has ended before
                    return
                mover.wait(0.03)
            if self.before_the_rim() < WAITS - 20:         # the arm would touch it
                raise Refused('Too near to the container to raise the arm')
            self.rises = True
            self.get_up()
            self.think_ahead()
        except Exception as e:
            self.trouble = e

    def prepare(self, rim, now, found):
        """Where to stand and how to hold the arm there. Into found[0], None if that is not possible."""
        try:
            found[0] = self.calculate(place_to_stand, self.grip.held, rim, now, self.grip.config['correction_mm'])
        except Stopped:
            found[0] = None

    @staticmethod
    def agree(a, b, place, height, direction):
        """Is it the same rim? How far apart along the way into the container, not along the rim."""
        c, s = math.cos(b.direction), math.sin(b.direction)
        x, y = a.place(0.0, a.sidewards())
        apart = c * (x - b.point[0]) + s * (y - b.point[1])
        return abs(apart) <= place and abs(a.height - b.height) <= height and \
            abs(math.remainder(a.direction - b.direction, math.tau)) <= direction

    def before_the_rim(self):
        rim = self.rim_now()
        return rim.point[0] * math.cos(rim.direction) + rim.point[1] * math.sin(rim.direction)

    def plan_now(self):
        with self.grip.mover.timing.measure('plan after arriving'):
            plan = self.plan(None)
        if plan.problem:
            raise Refused(f'Arrived, but the arm cannot put it there: {plan.problem}')
        return plan

    # ------------------------------------------------------------ over the rim

    def release(self, plan):
        """Without waiting for the arm to stand still: the clearance is large enough for what it lags behind."""
        grip, mover = self.grip, self.grip.mover
        grip.hovering = None
        start = np.array(mover.arm, float)
        # The arm stays up there afterwards. The robot backs off until the gripper is out over the front rim: whatever moves the
        # arm next does not know that there is a container
        back = max(BACK, plan.inwards / 1000.0 + CLEAR)
        self.letting_go(back)
        self.say('Putting it in ...' if plan.reaches_middle else 'Putting it in, not in the middle: the arm does not reach further ...')
        with mover.timing.measure('over the rim'):
            self.move([*plan.way, plan.path[1]], plan.at_once)
            self.arrive()
            grip.release()
            self.move([plan.path[0]])
        if self.leaves_backing_off and self.has_driven:
            self.owes = back, self.odometry.pose
            grip.say('Put in.')
            return
        with mover.timing.measure('backing off'):
            ok, reason = self.driver.straight(-back, mover.stop_event.is_set,
                                              self.say, quick=True)
        mover.check_stop()
        if not ok:
            if self.has_driven:
                self.note += f' (did not back off: {reason}. The arm is still above it)'
            else:                                                       # the way it came is known to be free
                self.move([*reversed(plan.way[:-1]), start])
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

    def move(self, way, at_once=False):
        """at_once: in one go, else with a stop at each corner: rounded it may touch something."""
        mover = self.grip.mover
        for part in [way] if at_once else [[q] for q in way]:
            mover.move_path(part)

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
