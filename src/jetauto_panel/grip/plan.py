#!/usr/bin/env python3
# encoding: utf-8
"""Turns a suggested grip (grip/suggestion.py) into servo positions: above the object, down, close.

No ROS and no robot motion in here. Everything is planned from the one image, because the camera neither sees
the gripper nor measures depth close to an object: after the image the arm moves blindly. Lengths in mm.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from jetauto_panel.arm import geometry as geo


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


@dataclass
class GripPlan:
    grip: dict
    problem: str = ''              # why it cannot be done, '' = it can
    hint_missing: bool = False     # problem without the search for the direction to drive (plan_grip(hint=False))
    top: tuple = (0, 0, 0)         # gripped surface, base_link
    target: tuple = (0, 0, 0)      # fingertips when gripping, base_link, without the correction
    tilt: float = 0.0              # degrees
    close_pulse: int = 0           # as far as possible, the object stops the fingers before
    hover_height: float = 0.0      # fingertips above the object
    closing_deg: float = 0.0       # closing direction seen from above: 0 = forward / back, 90 = left / right
    image_pulses: tuple = ()       # to plan again later, e.g. to put the object down turned
    highest_z: float = None
    path: list = field(default_factory=list)   # servo positions 1 - 5: [above the object, grip]


def to_base(point, image_pulses):
    pose = geo.camera_pose(image_pulses)
    return pose[:3, :3] @ np.asarray(point, float) + pose[:3, 3]


def plan_grip(grip, image_pulses, correction=(0, 0, 0), highest_z=None, config=None, closing_deg=None, hint=True,
              wrist=None):
    """grip: dict with point, angle, width, drop, slope. image_pulses: servos 1 - 5 at the image.

    Every grip is tried, whatever its rating: too wide or too flat only limits the values planned with. The only
    reason against it (plan.problem) is that the arm has no way there.

    correction: added to every gripper position, found by comparing with the real arm.
    highest_z: top of the highest object in the image (base_link).
    closing_deg: closing direction seen from above, in degrees (see GripPlan), default = as the grip needs it.
    hint: if it cannot be reached, search in which direction to drive (takes a few 0.1 s), otherwise only say why.
    wrist: where servo 5 is now, default: as at the image. It turns from there by at most a quarter turn.
    """
    cfg = config or PlanConfig()
    start = np.array(image_pulses, float)          # the arm solutions near this one are wanted
    if wrist is not None:
        start[4] = wrist
    plan = GripPlan(grip, image_pulses=tuple(image_pulses), highest_z=highest_z)
    width = min(grip['width'], cfg.max_opening - 2)          # wider than the fingers: try it fully open

    top = to_base(grip['point'], image_pulses)
    angle = math.radians(grip['angle'])
    closing = geo.camera_pose(image_pulses)[:3, :3] @ np.array([math.cos(angle), math.sin(angle), 0.0])
    if closing_deg is not None:
        closing = np.array([math.cos(math.radians(closing_deg)), math.sin(math.radians(closing_deg)), 0.0])
    plan.closing_deg = math.degrees(math.atan2(closing[1], closing[0])) % 180
    plan.top = tuple(top)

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

    for insertion in insertions:                            # the deepest first that the arm can do
        target = top.copy()
        target[2] = max(top[2] - insertion, geo.FLOOR_Z + cfg.bottom_gap,
                        min(top[2] - min(insertion, 6.0), geo.FLOOR_Z + forward + 1))
        target[2] = max(min(target[2], top[2] - cfg.min_insertion), geo.FLOOR_Z + cfg.bottom_gap)
        plan.target = tuple(target)
        deepest = geo.tip_offset(width)[0] + target[2] - geo.FLOOR_Z
        plan.close_pulse = min(geo.GRIPPER_CLOSED, geo.opening_to_pulse(geo.opening_for_reach(deepest)))
        path, reason = _find_path(target, closing, width, hover_z, start, correction, cfg)
        if path:
            plan.path, plan.tilt = path
            return plan

    # Tell in which direction the robot has to drive
    plan.problem = reason
    if not hint:
        plan.hint_missing = True
        return plan
    for distance in range(10, 260, 10):
        for sign, word in ((-1, 'forward'), (1, 'back')):
            moved = target + np.array([sign * distance, 0, 0])
            if _find_path(moved, closing, width, hover_z, start, correction, cfg)[0]:
                plan.problem = f'{reason}, drive about {distance / 10:.0f} cm {word} and take a new image'
                return plan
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


def safe_way(start, goal, imaging_pose, opening=0.0, floor_z=geo.FLOOR_Z):
    """Servo positions to go through from start to goal, or None if every way touches something.

    The servos move evenly between two positions. If the gripper is low, it is first lifted straight up.
    """
    reach = geo.tip_offset(opening)[0]

    def height(q):
        return geo.tip_position(q, opening)[2]

    def is_free(a, b, leaving):
        lowest = min(height(a), height(b)) - 10
        for share in np.linspace(0, 1, 15)[1:]:
            q = a + (b - a) * share
            # The start may already be close to the floor, it only has to get away from there
            margin = 0.0 if leaving and share < 0.4 else 3.0
            if geo.collision(q, reach, floor_z, margin, margin) or height(q) < lowest:
                return False
        return True

    start, goal, imaging_pose = (np.asarray(q, float) for q in (start, goal, imaging_pose))
    ways = [[goal], [imaging_pose, goal]]
    if height(start) < floor_z + 60:
        lifted = _lift(start, opening, floor_z + 60)
        if lifted is not None:
            ways = [[lifted] + way for way in ways] + ways[1:]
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
