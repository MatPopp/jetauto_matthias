#!/usr/bin/env python3
# encoding: utf-8
"""Turns a suggested grip (grip/suggestion.py) into servo positions: above the object, down, close.

No ROS and no robot motion in here. Everything is planned from the one image, because the camera neither sees
the gripper nor measures depth close to an object: after the image the arm moves blindly. Lengths in mm.
"""
import math
from dataclasses import dataclass, field, replace

import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.profile import profile
FLAT = 35.0              # mm: what is not higher is only gripped well if both fingertips are at the same height,
LEVEL = 3.0              # so far apart at most with the gripper open. A lighter was missed three times with 9 - 11, held once with 5
WRONG_WAY = 'it can only be gripped lengthwise'      # GripPlan.problem if none of its grips is allowed (grip/grip_widget.py)


@dataclass
class PlanConfig:
    max_opening: float = 57.0
    min_insertion: float = 1.5     # on something flat the fingers reach at least this far below its top, unless the floor is in the way
    max_insertion: float = 20.0    # fingers go at most this far down beside an object with a steep top ...
    flat_slope: float = 0.4        # ... flat or gently rounded (suggestion.top_slope): as deep as the gripper allows,
    palm_gap: float = 5.0          # until the palm is this far above the object
    insertion_step: float = 6.0    # if the arm cannot reach that deep: less, in these steps
    unknown_insertion: float = 8.0 # ... if the depth beside the object could not be measured
    bottom_gap: float = 3.0        # stay this far above the floor or whatever is beside the object
    hover_height: float = 30.0     # fingertips above the object before going down
    others_gap: float = 10.0       # ... and above the highest object in the image
    max_curve: float = 8.0         # on the way down the fingertips may be this far beside the straight line
    # Gripper straight down if possible, otherwise tilted. Positive: fingertips point away from the robot
    tilts: tuple = (0, 5, -5, 10, -10, 15, 20, 25, 30)
    tilts_flat: tuple = (0, 2, -2, 3, -3, 5, -5, 10, -10, 15, 20, 25, 30)      # for something flat, see LEVEL


@dataclass
class GripPlan:
    grip: dict
    problem: str = ''              # why it cannot be done, '' = it can
    top: tuple = (0, 0, 0)         # gripped surface, base_link
    target: tuple = (0, 0, 0)      # fingertips when gripping, base_link, without the correction
    tilt: float = 0.0              # degrees
    close_pulse: int = 0           # as far as possible, the object stops the fingers before
    hover_height: float = 0.0      # fingertips above the object
    closing_deg: float = 0.0       # closing direction seen from above: 0 = forward / back, 90 = left / right
    image_pulses: tuple = ()       # to plan again later, e.g. to put the object down turned
    highest_z: float = None
    path: list = field(default_factory=list)   # servo positions 1 - 5: [above the object, grip]
    way: list = field(default_factory=list)    # plan_put_into only: how to get above the opening,
    inwards: float = 0.0                       # how far behind the front rim it is released (mm),
    reaches_middle: bool = True                # and if that is as far as wanted
    free: object = None                        # free(servos 1 - 5): is that away from the container?
    at_once: bool = False                      # and the arm need not stop on the way there, see plan_release()


def is_flat(plan):
    return plan.top[2] - geo.FLOOR_Z < FLAT


def fingers_apart(plan):
    """How much higher one fingertip is than the other with the gripper open, mm. It depends on the tilt and the closing direction."""
    return abs(float(geo.gripper_pose(plan.path[-1])[2, 1])) * PlanConfig.max_opening


def is_level(plan):
    """Good enough for how high the object is."""
    return bool(plan.path) and (not is_flat(plan) or fingers_apart(plan) <= LEVEL)


def plan_grip(grip, image_pulses, correction=(0, 0, 0), highest_z=None, config=None, closing_deg=None, wrist=None):
    """grip: dict with point, angle, width, drop, slope. image_pulses: servos 1 - 5 at the image.

    Every grip is tried, whatever its rating: too wide or too flat only limits the values planned with. The only
    reason against it (plan.problem) is that the arm has no way there.

    correction: added to every gripper position, found by comparing with the real arm.
    highest_z: top of the highest object in the image (base_link).
    closing_deg: closing direction seen from above, in degrees (see GripPlan), default = as the grip needs it.
    wrist: where servo 5 is now, default: as at the image. It turns from there by at most a quarter turn.
    """
    cfg = config or PlanConfig()
    start = np.array(image_pulses, float)          # the arm solutions near this one are wanted
    if wrist is not None:
        start[4] = wrist
    plan = GripPlan(grip, image_pulses=tuple(image_pulses), highest_z=highest_z)
    width = min(grip['width'], cfg.max_opening - 2)          # wider than the fingers: try it fully open

    top = geo.camera_to_base(grip['point'], image_pulses)
    angle = math.radians(grip['angle'])
    closing = geo.camera_pose(image_pulses)[:3, :3] @ np.array([math.cos(angle), math.sin(angle), 0.0])
    if closing_deg is not None:
        closing = np.array([math.cos(math.radians(closing_deg)), math.sin(math.radians(closing_deg)), 0.0])
    plan.closing_deg = math.degrees(math.atan2(closing[1], closing[0])) % 180
    plan.top = tuple(top)
    if is_flat(plan):
        cfg = replace(cfg, tilts=cfg.tilts_flat)

    drop, slope = grip['drop'], grip.get('slope')
    if drop is None or math.isnan(drop):
        insertions = [cfg.unknown_insertion]
    else:
        below = drop - cfg.bottom_gap                       # how far down the surroundings allow
        usual = min(cfg.max_insertion, below)
        insertions = [usual]
        if slope is not None and slope <= cfg.flat_slope:   # flat top: the deeper, the better it holds
            deepest_allowed = min(below, geo.tip_offset(width)[0] - geo.PALM_REACH - cfg.palm_gap)
            insertions = list(np.arange(deepest_allowed, usual, -cfg.insertion_step)) + insertions
    # The fingertips move forward while closing. If the object is thinner than expected or missing, they must
    # not press on the floor: stay higher, as long as enough of the object remains between the fingers
    closed = geo.pulse_to_opening(geo.GRIPPER_CLOSED)
    forward = geo.tip_offset(closed)[0] - geo.tip_offset(width)[0]
    hover_z = top[2] + cfg.hover_height
    if highest_z is not None:
        hover_z = max(hover_z, highest_z + cfg.others_gap)
    plan.hover_height = hover_z - top[2]

    checked = False
    # The deepest first that the arm can do. If it cannot do the last one, it cannot do the others: each takes up to 0.1 s
    for insertion in ([insertions[-1]] if len(insertions) > 2 else []) + insertions:
        target = top.copy()
        target[2] = max(top[2] - insertion, geo.FLOOR_Z + cfg.bottom_gap,
                        min(top[2] - min(insertion, 6.0), geo.FLOOR_Z + forward + 1))
        target[2] = max(min(target[2], top[2] - cfg.min_insertion), geo.FLOOR_Z + cfg.bottom_gap)
        plan.target = tuple(target)
        deepest = geo.tip_offset(width)[0] + target[2] - geo.FLOOR_Z
        plan.close_pulse = min(geo.GRIPPER_CLOSED, geo.opening_to_pulse(geo.opening_for_reach(deepest)))
        path, reason = _find_path(target, closing, width, hover_z, start, correction, cfg)
        checked, only_checks = True, len(insertions) > 2 and not checked
        if path and not only_checks:
            plan.path, plan.tilt = path
            return plan
        if only_checks and not path:
            break

    plan.problem = reason
    return plan


def plan_place(held, xy, correction=(0, 0, 0), config=None, closing_deg=None, wrist=None):
    """The way to set down what was gripped with `held` (GripPlan), at (x, y) of base_link instead of where it was.

    The fingertips end at the same height as at gripping: the object was on the floor then and will be again.
    closing_deg and wrist: as in plan_grip, default = as at gripping.
    """
    cfg = config or PlanConfig()
    deg = held.closing_deg if closing_deg is None else closing_deg
    closing = np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg)), 0.0])
    start = np.array(held.path[1], float)
    if wrist is not None:
        start[4] = wrist
    target = np.array([xy[0], xy[1], held.target[2]], float)
    hover_z = held.top[2] + cfg.hover_height
    plan = GripPlan(held.grip, top=(float(xy[0]), float(xy[1]), held.top[2]), target=tuple(target),
                    closing_deg=deg % 180, image_pulses=held.image_pulses, close_pulse=held.close_pulse,
                    hover_height=cfg.hover_height, highest_z=held.highest_z)
    path, reason = _find_path(target, closing, min(held.grip['width'], cfg.max_opening - 2), hover_z, start, correction, cfg)
    if path:
        plan.path, plan.tilt = path
    else:
        plan.problem = reason
    return plan


@dataclass
class PutIntoConfig:
    tilts: tuple = tuple(range(0, 80, 5))
    # (object and gripper above the rim while they pass it, away from it, from the bottom and from the walls on the way
    # down). The next one only if the arm does not reach that high or deep
    small: float = 100.0           # mm long: up to there the fingers are side by side when they open, see _plan_put_into()
    clearances: tuple = ((45.0, 15.0), (30.0, 12.0), (20.0, 10.0))
    step: float = 10.0             # raster of places and heights that are tried
    least_inside: float = 30.0     # tips at least this far behind the front rim
    behind_rim: float = 20.0       # tips this far behind it are over the opening, if the arm is there already
    behind_edge: float = 60.0      # without an opening: aim for this far behind the edge
    tries: int = 4                 # so many places without a free way there, then it gives up
    steep: float = 0.5             # mm of a lower release that one degree of tilt is worth
    below_rim: float = 50.0        # it lets go so far below the rim if the arm gets there,
    falls: float = 150.0           # and with the object not higher above the bottom. Deeper only takes longer.
    # Where straight down gets neither that low nor below the rim, it only dips: servos 2 - 4 by so many steps, 5 - 6 cm in 0.5 s. Straight down it
    # was 3 cm in 1.4 s at a rim 24 cm high (16 of 16 on 2026-12-30)
    dip: float = 30.0


# GripPlan.free of a put-into plan. Not closures: a plan comes back from another process (grip/planner.py)

@dataclass(eq=False)
class _Clear:
    """Are the arm and the held object at these servo positions clear of the floor, the robot and the container?"""
    thing: np.ndarray          # the held object in the gripper frame
    rim: object                # container.Rim, shifted by the correction
    reach: float
    floor_z: float
    lift: np.ndarray           # the correction in height
    above: float               # clearance above the rim
    beside: float              # ... and beside the walls

    def __call__(self, q, above=None, beside=None):
        points = np.concatenate([geo.outline(q), (self.thing @ geo.gripper_pose(q).T)[:, :3]]) - self.lift
        return not geo.collision(q, self.reach, self.floor_z, 3.0, 3.0) and not self.rim.touches(
            points, self.beside if beside is None else beside, self.above if above is None else above)


def _anywhere(q, **clearance):
    return True


def _low_enough(rim, hangs, cfg):
    """z of the tips where it lets go. The bottom counts as on the floor: rim.inside is only the lowest place that was seen."""
    return geo.FLOOR_Z + max(cfg.step, min(rim.height - cfg.below_rim, cfg.falls + hangs))


def plan_put_into(held, rim, now, correction=(0, 0, 0), config=None, with_way=True):
    """The way to put what was gripped with `held` (GripPlan) into the container (grip/container.py: Rim).

    now: servos 1 - 5. plan.path: [above the opening, release], plan.way: from now to above the opening. The fingers
    close at right angles to the rim, so the long side of the object is parallel to it and stays level when tilted.
    With the arm tilted one finger is above the other then, and a plastic bag stays lying on the lower one (2026-12-29). What is
    known to be small (held.grip['length'], mm) is turned: the fingers are side by side, it falls between them.
    plan.problem says why it cannot be done from where the robot stands. with_way=False: only if the arm reaches it.
    """
    cfg = config or PutIntoConfig()
    small = (held.grip.get('length') or math.inf) <= cfg.small
    for clearance in cfg.clearances:
        for level in (True, False) if small else (False,):
            plan = _plan_put_into(held, rim, now, correction, cfg, with_way, *clearance, level)
            if not plan.problem:
                return plan
    return plan


def _plan_put_into(held, rim, now, correction, cfg, with_way, over_rim, clear, level=False):
    """level: the fingers close along the rim, so they are side by side however the arm is tilted."""
    now, correction = np.asarray(now, float), np.asarray(correction, float)
    width = min(held.grip['width'], PlanConfig.max_opening - 2)
    reach, floor_z = geo.tip_offset(width)[0], geo.FLOOR_Z + correction[2]
    hangs = held.target[2] - geo.FLOOR_Z                         # the object stood on the floor when it was gripped
    thing = _held_object(held, width, hangs, max(25.0, held.grip['length'] / 2)) if level else _held_object(held, width, hangs)
    # Everything the arm is sent to is shifted by the correction, so the rim is, too
    rim_seen = rim
    rim = rim.moved(shift=correction[:2])
    lift = np.array([0, 0, correction[2]])

    free = _Clear(thing, rim, reach, floor_z, lift, clear, clear)

    across = rim.direction + (math.pi / 2 if level else 0.0)
    closing = np.array([math.cos(across), math.sin(across), 0.0])
    start = np.array(held.path[1], float)
    start[4] = now[4]
    plan = GripPlan(held.grip, top=held.top, close_pulse=held.close_pulse, image_pulses=held.image_pulses,
                    highest_z=held.highest_z, closing_deg=math.degrees(across) % 180, free=replace(free, above=5.0, beside=5.0))
    sidewards = rim.sidewards()
    middle = rim.opening / 2 if rim.opening else cfg.behind_edge
    reason, ways, blocked = 'out of reach', None, 0
    for inwards in np.arange(middle, min(middle, cfg.least_inside) - 1, -cfg.step):      # as far in as the arm reaches
        xy = rim.place(inwards, sidewards)
        found = []
        for tilt in cfg.tilts:
            solve = lambda z, near: geo.solve((*xy, z + lift[2]), closing, tilt, width, near)
            above, z = None, geo.FLOOR_Z + rim.height + over_rim + 0.7 * hangs
            for z in np.arange(z, z + 80, cfg.step):
                q = solve(z, start)
                if q is None:
                    break
                if free(q, over_rim):
                    above = q
                    break
            if above is None:
                continue
            lowest, at = above, z
            for z in np.arange(z - cfg.step, _low_enough(rim, hangs, cfg) - cfg.step, -cfg.step):
                q = solve(z, lowest)
                if q is None or not all(free(above + (q - above) * share) for share in np.linspace(0, 1, 6)[1:]):
                    break
                lowest, at = q, z
            found.append((at + cfg.steep * tilt, tilt, above, lowest, at))
        for _, tilt, above, lowest, at in sorted(found, key=lambda f: f[:2]):
            way = []
            if with_way:
                if ways is None:
                    high = geo.FLOOR_Z + rim.height + over_rim + 20 + hangs + lift[2]
                    ways = _ways_up(now, width, high, free, start)
                way = next((w + [above] for w in ways if _is_free(w[-1] if w else now, above, free, leaving=not w)), None)
                if way is None:
                    reason = 'no free way over the rim from here, raise the arm first'
                    blocked += 1
                    if blocked == cfg.tries:
                        plan.problem = reason
                        return plan
                    continue
            if at - geo.FLOOR_Z > max(rim.height, cfg.falls + hangs):
                lowest = _dip(above, free, width, cfg.dip)
                at = float(geo.tip_position(lowest, width)[2] - lift[2])
            plan.path, plan.tilt, plan.way = [above, lowest], tilt, way
            plan.target = (*rim_seen.place(inwards, sidewards), at)
            plan.inwards, plan.reaches_middle = float(inwards), inwards == middle
            return plan
    plan.problem = reason
    return plan


def _dip(above, free, width, steps):
    """The lowest place of the tips that servos 2 - 4 reach with a short movement."""
    ways = [np.array([0.0, a, b, c, 0.0]) for a in (-steps, -steps / 2, 0.0) for b in (-steps, -steps / 2, 0.0) for c in (-steps, -steps / 2, 0.0)]
    for way in sorted(ways, key=lambda way: geo.tip_position(above + way, width)[2]):
        if not way.any() or all(free(above + share * way) for share in (0.33, 0.67, 1.0)):
            return above + way


def plan_release(held, rim, now, correction, ahead, limits, period):
    """All that is needed before the arm goes over the rim. ahead: the plan made for about this place while the robot drove there, or
    None. It is taken if it is free here, too. limits, period: how the arm moves (arm/profile.py)."""
    plan = ahead and fits_here(ahead, rim, now, correction, limits, period)
    if plan:
        return plan
    plan = plan_put_into(held, rim, now, correction)
    if plan.problem:
        plan = plan_let_go_here(held, rim, now, correction) or plan
    if not plan.problem:
        plan.at_once = _free_along(plan.free, now, [*plan.way, plan.path[1]], limits, period)
    return plan


def _free_along(free, now, way, limits, period, **clearance):
    points = profile([now, *way], limits, period)
    return all(free(p.q, **clearance) for p in points[len(points) // 8:])       # it may start close to it


def fits_here(plan, rim, now, correction, limits, period):
    """The plan for the place where the robot stands really, up to 2.5 cm beside: None if it does not fit there."""
    cfg = PutIntoConfig()
    if plan.problem:
        return None
    inwards, _ = rim.seen_at(plan.target[:2])
    if inwards < cfg.least_inside or rim.opening and inwards > rim.opening - cfg.behind_rim:
        return None
    clear = cfg.clearances[-1][1]
    free = replace(plan.free, rim=rim.moved(shift=tuple(correction[:2])))
    if not _free_along(free, now, [*plan.way, plan.path[1]], limits, period, above=clear, beside=clear):
        return None
    return replace(plan, free=free, inwards=float(inwards), at_once=True)


def plan_let_go_here(held, rim, now, correction=(0, 0, 0), config=None):
    """For an arm that has the object over the opening already, or behind the edge: lower it as far as possible and let go.
    None if it is not there. Works where plan_put_into() finds nothing, because the arm needs no clearance to get there."""
    cfg = config or PutIntoConfig()
    now, correction = np.asarray(now, float), np.asarray(correction, float)
    width = min(held.grip['width'], PlanConfig.max_opening - 2)
    pose, tips = geo.gripper_pose(now), geo.tip_position(now, width) - correction
    inwards, sidewards = rim.seen_at(tips[:2])
    left, right = rim.ends
    if inwards < cfg.behind_rim or rim.opening and inwards > rim.opening - cfg.behind_rim or \
            left is not None and sidewards > left or right is not None and -sidewards > right or \
            tips[2] - geo.FLOOR_Z < rim.height:
        return None
    yaw = -math.radians((500 - now[0]) * geo.DEG_PER_PULSE)
    tilt = math.degrees(math.atan2(pose[0, 0] * math.cos(yaw) + pose[1, 0] * math.sin(yaw), -pose[2, 0]))
    reach, clear, lift = geo.tip_offset(width)[0], cfg.clearances[-1][1], np.array([0, 0, correction[2]])
    thing = _held_object(held, width, held.target[2] - geo.FLOOR_Z)
    seen = rim.moved(shift=correction[:2])

    free = _Clear(thing, seen, reach, geo.FLOOR_Z + correction[2], lift, clear, clear)

    lowest = now
    for z in np.arange(tips[2] - cfg.step, _low_enough(rim, held.target[2] - geo.FLOOR_Z, cfg) - cfg.step, -cfg.step):
        q = geo.solve((*(tips[:2] + correction[:2]), z + correction[2]), pose[:3, 1], tilt, width, lowest)
        if q is None or not all(free(now + (q - now) * share) for share in np.linspace(0, 1, 6)[1:]):
            break
        lowest = q
    return GripPlan(held.grip, top=held.top, target=tuple(geo.tip_position(lowest, width) - correction), tilt=tilt,
                    close_pulse=held.close_pulse, image_pulses=held.image_pulses, highest_z=held.highest_z,
                    path=[now, lowest], inwards=float(inwards), free=_anywhere)


SMALL = GripPlan({'width': 30.0}, top=(200.0, 0.0, geo.FLOOR_Z + 30), target=(200.0, 0.0, geo.FLOOR_Z + 15),
                 path=[(500, 361, 310, 72, 500)] * 2)          # stands for the object as long as none is held


def reach_of_rim(held, rim, now, correction=(0, 0, 0)):
    """Text: can the arm put the held object (None: a small one) in, from here or at all?"""
    thing = held or SMALL
    if not plan_put_into(thing, rim, now, correction, with_way=False).problem:
        return 'within reach of the arm'
    if place_to_stand(thing, rim, now, correction) is None:
        return TOO_HIGH
    return 'within reach after driving there'


TOO_HIGH = 'the arm does not get over it, wherever the robot stands'


def place_to_stand(held, rim, now, correction=(0, 0, 0)):
    """(distance, plan): so far (mm) before the rim the robot's middle has to stand, facing it. None: the arm does not
    get over it from anywhere. The robot's front is 160 mm ahead of its middle."""
    for clearance in PutIntoConfig.clearances:
        for distance in (220.0, 210.0, 200.0):               # nearer it has touched the container in the simulation
            plan = plan_put_into(held, rim.ahead(distance), now, correction, PutIntoConfig(clearances=(clearance,)), False)
            if not plan.problem:
                return distance, plan
    return None


def arm_and_object(held, pulses):
    """(n, 3) points in base_link on the arm and on the held object (None: nothing is held), for what the lidar sees of them."""
    arm = geo.outline(pulses)
    if held is None:
        return arm
    thing = _held_object(held, min(held.grip['width'], PlanConfig.max_opening - 2), held.target[2] - geo.FLOOR_Z, long=60.0)
    return np.vstack([arm, (thing @ geo.gripper_pose(pulses).T)[:, :3]])


def _held_object(held, width, hangs, long=25.0):
    """The object as points in the gripper frame: a box around it, with some more if it was gripped at an angle."""
    tip = geo.tip_offset(width)
    slanted = hangs * math.sin(math.radians(abs(held.tilt)))
    half, long = width / 2 + 5 + slanted, long + slanted          # it is often a bit wider than measured
    back = min(max(0.0, held.top[2] - held.target[2]), tip[0] - geo.PALM_REACH)
    return np.array([(tip[0] + a, b, tip[2] + c, 1.0) for a in np.linspace(-back, hangs, 5)
                     for b in np.linspace(-half, half, 5) for c in np.linspace(-long, long, 5)])


def _ways_up(now, opening, high, free, start):
    """[[], [servo positions], ...]: free ways to somewhere from where the arm can go on over the rim. high: tips there."""
    tip = geo.tip_position(now, opening)
    yaw, closing = math.atan2(tip[1], tip[0] - 46.6), geo.gripper_pose(now)[:3, 1]
    places = [_lift(now, opening, max(high, tip[2]))]                     # straight up, or up and back over the robot
    for back in (180.0, 150.0, 120.0):
        for tilt in (30, 50, 75):
            places.append(geo.solve((46.6 + back * math.cos(yaw), back * math.sin(yaw), high), closing, tilt, opening, start))
    return [[]] + [[q] for q in places if q is not None and _is_free(now, q, free, leaving=True)]


def _is_free(a, b, free, leaving):
    for share in np.linspace(0, 1, 13)[1:]:
        near = 0.0 if leaving and share < 0.4 else 5.0           # it may stand close to the container already
        if not free(a + (b - a) * share, near, near):
            return False
    return True


def _find_path(target, closing, opening, hover_z, start, correction, cfg):
    """((servo positions from above the object down to the grip, tilt), '') or (None, reason)."""
    correction = np.asarray(correction, float)
    reach = geo.tip_offset(opening)[0]
    reason = ''
    for tilt in cfg.tilts:
        # up along the direction of approach, so that the fingers slide along the object
        yaw = math.atan2(target[1] + correction[1], target[0] + correction[0] - 46.6)
        up = -geo.approach_direction(yaw, tilt)
        bottom = target + correction
        above = bottom + up * (hover_z - target[2]) / up[2]
        q_above = geo.solve(above, closing, tilt, opening, start)
        q_grip = None if q_above is None else geo.solve(bottom, closing, tilt, opening, q_above)
        if q_grip is None:
            continue
        # One motion from above to the grip. All servos move evenly, so the way is slightly curved
        for share in np.linspace(0, 1, 7):
            q = q_above + (q_grip - q_above) * share
            touching = geo.collision(q, reach, geo.FLOOR_Z + correction[2], cfg.bottom_gap)
            if touching:
                reason = reason or touching
                break
            if np.linalg.norm(np.cross(geo.tip_position(q, opening) - bottom, up)) > cfg.max_curve:
                break
        else:
            return ([q_above, q_grip], tilt), ''
    return None, reason or 'out of reach'


def way_is_free(start, goal, reach, floor_z, leaving=True, allowed=lambda q: True):
    """Can the servos move evenly from start to goal without touching the floor or the robot?

    reach: distance of the fingertips. leaving: the start may already be close to something and only has to get away.
    """
    for share in np.linspace(0, 1, 15)[1:]:
        q = start + (goal - start) * share
        margin = 0.0 if leaving and share < 0.4 else 3.0
        if geo.collision(q, reach, floor_z, margin, margin) or not allowed(q):
            return False
    return True


RAISED = 240             # pulses of servo 2


def safe_way(start, goal, imaging_pose, opening=0.0, floor_z=geo.FLOOR_Z):
    """Servo positions to go through from start to goal, or None if every way touches something.

    The servos move evenly between two positions. If the gripper is low, it is first lifted straight up. If nothing else goes, the arm is
    raised where it is: turned far to the side, low beside the robot, a tenth of all positions had no way.
    """
    reach = geo.tip_offset(opening)[0]

    def height(q):
        return geo.tip_position(q, opening)[2]

    def is_free(a, b, leaving):
        lowest = min(height(a), height(b)) - 10
        return way_is_free(a, b, reach, floor_z, leaving, lambda q: height(q) >= lowest)

    start, goal, imaging_pose = (np.asarray(q, float) for q in (start, goal, imaging_pose))
    ways = [[goal], [imaging_pose, goal]]
    if height(start) < floor_z + 60:
        lifted = _lift(start, opening, floor_z + 60)
        if lifted is not None:
            ways = [[lifted] + way for way in ways] + ways[1:]
    else:
        raised = start + RAISED * (np.arange(len(start)) == 1)
        ways += [[raised, goal], [raised, imaging_pose, goal]]
    for way in ways:
        points = [start] + way
        if all(is_free(a, b, i == 0) for i, (a, b) in enumerate(zip(points, points[1:]))):
            return way
    return None


def _lift(q, opening, z):
    """The same gripper direction straight above, at height z. None if out of reach."""
    pose = geo.gripper_pose(q)
    approach, closing = pose[:3, 0], pose[:3, 1]
    yaw = -math.radians((500 - q[0]) * geo.DEG_PER_PULSE)
    tilt = math.degrees(math.atan2(approach[0] * math.cos(yaw) + approach[1] * math.sin(yaw), -approach[2]))
    position = geo.tip_position(q, opening)
    for target_tilt in (tilt, tilt / 2, tilt + 15, tilt + 30):
        lifted = geo.solve((position[0], position[1], z), closing, target_tilt, opening, q)
        if lifted is not None and np.abs(lifted - q).max() < 300:
            return lifted
    return None
