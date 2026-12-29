#!/usr/bin/env python3
# encoding: utf-8
"""Geometry of the arm, its camera and its gripper: servo positions <-> positions in space.

No ROS and no robot motion in here. Lengths in mm, frame "base_link": x forward, y left, z up, the floor is
at z = -25. Servo positions are the raw values 0 - 1000 (240 degrees), in the order of the servos 1 - 5.

Everything comes from one model, so that a point seen by the camera and the fingertips fit together:
~/ros2_ws/src/simulations/rosorin_description/urdf/pro/{arm,depth_camera,gripper}.urdf.xacro
(Hiwonder's kinematics service uses slightly other lengths and another origin.)
"""
import math

import numpy as np

FLOOR_Z = -25.0                       # base_link is 25 mm above the floor
DEG_PER_PULSE = 0.24
SERVO_MIN, SERVO_MAX = 5, 995
SHOULDER_MIN = 82.0         # servo 2: its end stop. Sent to 57 - 66, it has stopped at 79 - 80 five times, in free air

# (position, rpy, axis) of the joints 1 - 5 in the frame of the previous link
_JOINTS = (
    ((46.62, 0.075437, 160.44), (0.0087266, 0, 0), (-5.4513e-05, -0.0087266, -0.99996)),
    ((0.012011, 18.766, 30.345), (0, 0, 0), (0, 0.99996, -0.0087265)),
    ((0.25563, 0.74282, 85.13), (0, 0, 0), (0, 1, 0)),
    ((-0.56892, 0.74297, 85.147), (0, 0, 0), (0, 1, 0)),
    ((-1.0116, -18.014, 55.77), (0, 0, 0), (0, 0, -1)),
)
# Gripper frame on link 5: x = direction of approach, y = closing direction
_GRIPPER = ((0, 0, 3.0019), (-3.1416, -1.5681, 3.1416))
# Camera housing on link 4, then the image frame: x = right, y = down, z = viewing direction
_CAMERA = (((-36.369, -18.1, 46.638), (-1.5621, -1.5621, 1.5708)),
           ((22.511, -1.0257, 5.1917), (0, 0, 0)),
           ((0, 0, 0), (-math.pi / 2, 0, -math.pi / 2)))
# The camera looks a bit tilted compared with the model: measured from the (flat) floor in two images.
# Rotation vector in the image frame, degrees.
_CAMERA_TILT = (3.19, 1.65, 0.0)

# Gripper servo (10) -> opening between the fingers. Formula of Hiwonder (set_gripper_size), it agrees with
# the 3D model within 3 mm
_OPENING_PULSE = (200, 300, 400, 450, 500, 550, 600, 650, 700)
_OPENING_MM = (60.8, 57.9, 49.3, 43.2, 36.1, 28.0, 19.3, 10.2, 0.8)
GRIPPER_OPEN = 200                     # completely open
GRIPPER_CLOSED = 665                   # the servo is set to stop at 670, that leaves about 7 mm
# Opening -> distance of the fingertips from the gripper frame (3D model): they move forward while closing
_TIP_OPENING = (0.0, 11.3, 25.0, 37.1, 47.0, 53.9, 57.4)
_TIP_DISTANCE = (108.1, 107.6, 105.3, 101.3, 96.0, 89.7, 82.7)
_TIP_SIDE = -1.1                      # middle of the fingertip in z direction of the gripper frame. 3D model: 1.5, measured with a
#                                       ball (tools/ball_calibration.py, 2026-12-29): the best place turned with the wrist

# Front of the robot: up to this height it reaches this far forward (from the 3D model)
_CHASSIS_FRONT = ((31, 142), (60, 128), (150, 96), (210, 81))
_CHASSIS_HALF_WIDTH = 106


def _rpy(roll, pitch, yaw):
    (cr, sr), (cp, sp), (cy, sy) = ((math.cos(a), math.sin(a)) for a in (roll, pitch, yaw))
    return (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @
            np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]) @
            np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))


def _turn(axis, angle):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


def _transform(position, rotation):
    t = np.eye(4)
    t[:3, :3], t[:3, 3] = rotation, position
    return t


_JOINT_FRAMES = [(_transform(p, _rpy(*r)), a) for p, r, a in _JOINTS]
_GRIPPER_FRAME = _transform(_GRIPPER[0], _rpy(*_GRIPPER[1]))
_CAMERA_HOUSING = _transform(_CAMERA[0][0], _rpy(*_CAMERA[0][1])) @ _transform(_CAMERA[1][0], _rpy(*_CAMERA[1][1]))
_tilt = np.radians(_CAMERA_TILT)
_CAMERA_FRAME = (_CAMERA_HOUSING @ _transform(_CAMERA[2][0], _rpy(*_CAMERA[2][1])) @
                 _transform((0, 0, 0), _turn(_tilt, np.linalg.norm(_tilt))))


def link_pose(pulses, joints):
    """4x4 pose of the link after the first `joints` joints, in base_link."""
    t = np.eye(4)
    for pulse, (frame, axis) in list(zip(pulses, _JOINT_FRAMES))[:joints]:
        t = t @ frame @ _transform((0, 0, 0), _turn(axis, math.radians((500 - pulse) * DEG_PER_PULSE)))
    return t


def _cross_matrix(axis):
    x, y, z = np.asarray(axis, float) / np.linalg.norm(axis)
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


_AXES = [_cross_matrix(a) for _, a in _JOINT_FRAMES]
_NUDGES = np.vstack([np.zeros(5), np.eye(5)])


def _gripper_poses(pulses):
    """gripper_pose() for many servo positions (n, 5) at once: (n, 4, 4). As fast as a single one."""
    angles = np.radians((500 - pulses) * DEG_PER_PULSE)
    t = np.broadcast_to(np.eye(4), (len(pulses), 4, 4))
    for i, ((frame, _), k) in enumerate(zip(_JOINT_FRAMES, _AXES)):
        turn = np.zeros((len(pulses), 4, 4))
        turn[:, 3, 3] = 1.0
        turn[:, :3, :3] = np.eye(3) + np.sin(angles[:, i, None, None]) * k + (1 - np.cos(angles[:, i, None, None])) * (k @ k)
        t = t @ (frame @ turn)
    return t @ _GRIPPER_FRAME


def gripper_pose(pulses):
    return link_pose(pulses, 5) @ _GRIPPER_FRAME


def camera_pose(pulses):
    """Pose of the image frame. The camera hangs on link 4, servo 5 does not turn it."""
    return link_pose(pulses, 4) @ _CAMERA_FRAME


def unproject(u, v, z, K):
    """Point(s) of the image frame seen at pixel (u, v) in depth z. Numbers, or arrays of one shape: (..., 3)."""
    return np.stack(np.broadcast_arrays((u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], np.asarray(z, float)), -1)


def camera_to_base(points, pulses):
    """Point(s) (..., 3) of the image frame in base_link, with the arm at `pulses`."""
    pose = camera_pose(pulses)
    return np.asarray(points, float) @ pose[:3, :3].T + pose[:3, 3]


def _to_pixel(point, K):
    return (K[0, 0] * point[0] / point[2] + K[0, 2], K[1, 1] * point[1] / point[2] + K[1, 2])


def project(point, pulses, K):
    """The pixel (u, v) where a point of base_link is seen with the arm at `pulses`, None if it is behind the camera.
    The pixel may lie outside the image."""
    pose = camera_pose(pulses)
    in_camera = pose[:3, :3].T @ (np.asarray(point, float) - pose[:3, 3])
    return None if in_camera[2] < 50.0 else _to_pixel(in_camera, K)


def opening_to_pulse(mm):
    return int(round(float(np.interp(-mm, [-v for v in _OPENING_MM], _OPENING_PULSE))))


def pulse_to_opening(pulse):
    return float(np.interp(pulse, _OPENING_PULSE, _OPENING_MM))


def tip_offset(opening):
    """Middle between the fingertips in the gripper frame, for an opening in mm."""
    return np.array([float(np.interp(opening, _TIP_OPENING, _TIP_DISTANCE)), 0.0, _TIP_SIDE])


def opening_for_reach(reach):
    """Smallest opening at which the fingertips are not further than `reach` from the gripper frame."""
    return float(np.interp(-reach, [-v for v in _TIP_DISTANCE], _TIP_OPENING))


def tip_position(pulses, opening):
    pose = gripper_pose(pulses)
    return pose[:3, :3] @ tip_offset(opening) + pose[:3, 3]


def approach_direction(yaw, tilt_deg):
    """Straight down for tilt 0, positive = the fingertips point away from the robot."""
    t = math.radians(tilt_deg)
    return np.array([math.sin(t) * math.cos(yaw), math.sin(t) * math.sin(yaw), -math.cos(t)])


def solve(position, closing, tilt_deg, opening, start):
    """Servo positions 1 - 5 that put the fingertips at `position`, or None if out of reach.

    closing: wanted closing direction (the sign does not matter), tilt_deg: see approach_direction().
    start: servo positions to start the search from, the solution nearest to them is wanted.
    """
    position, closing = np.asarray(position, float), np.asarray(closing, float)
    offset = tip_offset(opening)

    def errors(q):
        """At q and one step further with each of the servos: (6, 5)."""
        q = q + _NUDGES
        pose = _gripper_poses(q)
        approach, close = pose[:, :3, 0], pose[:, :3, 1]
        yaw = -np.radians((500 - q[:, 0]) * DEG_PER_PULSE)
        forward = approach[:, 0] * np.cos(yaw) + approach[:, 1] * np.sin(yaw)
        side = np.cross(approach, closing)
        return np.column_stack([pose[:, :3, :3] @ offset + pose[:, :3, 3] - position,
                                100 * (np.arctan2(forward, -approach[:, 2]) - math.radians(tilt_deg)),
                                100 * (close * side).sum(1) / np.maximum(1e-6, np.linalg.norm(side, axis=1))])

    # Quick check: the wrist (joint 4) can be at most two link lengths away from the shoulder (joint 2)
    yaw = math.atan2(position[1], position[0] - _JOINTS[0][0][0])
    wrist = position - approach_direction(yaw, tilt_deg) * (offset[0] + 58.8)
    if np.linalg.norm(wrist - (_JOINTS[0][0][0], 0, 190.8)) > 173:
        return None

    q = np.array(start, float)
    q[0] = 500 + math.degrees(yaw) / DEG_PER_PULSE
    all_errors = errors(q)
    e = all_errors[0]
    for _ in range(30):
        if np.abs(e).max() < 0.05:
            break
        jacobian = (all_errors[1:] - e).T
        # damped, so that it stays calm near the limit of the reach
        step = np.linalg.solve(jacobian.T @ jacobian + 1e-3 * np.eye(5), -jacobian.T @ e)
        q = q + step * min(1.0, 60 / max(1e-9, np.abs(step).max()))
        all_errors = errors(q)
        e = all_errors[0]
    if np.abs(e).max() > 0.5:
        return None
    # Half a turn of the gripper is the same grip. Take the one nearer to where servo 5 starts: the wrist
    # turns at most a quarter turn, and the same grip is always reached the same way
    half_turn = 180 / DEG_PER_PULSE
    around = float(start[4])
    q[4] = (q[4] - around + half_turn / 2) % half_turn - half_turn / 2 + around
    if not SERVO_MIN <= q[4] <= SERVO_MAX:       # at the end of the range: the other way round
        q[4] += half_turn if q[4] < SERVO_MIN else -half_turn
    if q.min() < SERVO_MIN or q[1] < SHOULDER_MIN or q.max() > SERVO_MAX:
        return None
    return q


def _corners(x, y, z):
    return np.array([(a, b, c, 1.0) for a in x for b in y for c in z])


# In the gripper frame, from the 3D model
PALM_REACH = 48                       # the palm ends this far in front of the gripper frame
_PALM = _corners((-3, PALM_REACH), (-32, 24), (-42, 11))
_FINGERS = np.concatenate([_corners((9, 83), (-48, 48), (-5, 8)),        # elbows of the open fingers
                           _corners((83, 90), (-39, 39), (-2, 5))])      # open fingertips
# In the frame of the camera housing
_HOUSING = _corners((-21, 0), (-38, 39), (-12, 11))


_LINK_RADIUS = 25.0                   # of the arm between its joints, and of the servos there


def _filled(corners, step=16.0):
    """Points spread over a box, so that none of its parts passes unnoticed between two of them."""
    low, high = corners[:, :3].min(0), corners[:, :3].max(0)
    axes = [np.linspace(a, b, max(2, int(math.ceil((b - a) / step)) + 1)) for a, b in zip(low, high)]
    return np.stack([*(g.ravel() for g in np.meshgrid(*axes)), np.ones(np.prod([len(a) for a in axes]))], 1)


_HAND = np.concatenate([_filled(_PALM), _filled(_FINGERS[:8]), _filled(_FINGERS[8:]), _filled(_corners((90, 108), (-39, 39), (-2, 5)))])
_HOUSING_FILLED = _filled(_HOUSING)


def outline(pulses):
    """(n, 3) points on the open gripper, the camera and the arm from joint 3 on: what may touch something ahead."""
    gripper = gripper_pose(pulses)
    joints = np.array([link_pose(pulses, n)[:3, 3] for n in (3, 4, 5)] + [gripper[:3, 3]])
    line = np.concatenate([a + (b - a) * np.linspace(0, 1, 6)[:, None] for a, b in zip(joints, joints[1:])])
    around = np.concatenate([line + _LINK_RADIUS * np.array(d) for d in
                             ((0, 0, -1), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0))])
    return np.concatenate([(_HAND @ gripper.T)[:, :3],
                           (_HOUSING_FILLED @ (link_pose(pulses, 4) @ _CAMERA_HOUSING).T)[:, :3], around])


def look_at(point, K, reference, start=None, weights=(0.0003, 0.01, 0.01, 0.002), pixel=None):
    """Servo positions 1 - 4 that turn the camera so that `point` (base_link, mm) is seen at the image centre.

    Aiming leaves freedom (3 tilting servos, 2 conditions). The wanted pose is the one that differs least from
    `reference` (servos 1 - 4, the imaging position), weighted per servo: the pan (servo 1) and the camera tilt
    (servo 4) are changed first, the height of the camera (servos 2, 3) as little as possible. So the pose is the
    imaging position when the point lies where the imaging position looks at, and it changes smoothly with the point.

    K: camera matrix. start: servos 1 - 4 to start the search from (default: reference). pixel: another wanted pixel.
    Returns (servos 1 - 4, error in pixels). The servos are kept inside their limits; the error is large if the
    point cannot be brought to the wanted pixel (e.g. behind the robot).
    """
    point = np.asarray(point, float)
    reference = np.asarray(reference, float)[:4]
    start = reference if start is None else np.asarray(start, float)[:4]
    q, error = _look_at(point, K, reference, start, weights, pixel)
    if error > 1.0 and not np.array_equal(start, reference):        # a bad start can get stuck at a servo limit
        again = _look_at(point, K, reference, reference, weights, pixel)
        if again[1] < error:
            q, error = again
    return q, error


def _look_at(point, K, reference, start, weights, pixel):
    q = np.array(start, float)
    wanted = np.array(pixel if pixel is not None else (K[0, 2], K[1, 2]), float)
    w = np.asarray(weights, float)
    # Pan towards the point first, the camera is not on the axis of servo 1 but near it
    q[0] = 500 + math.degrees(math.atan2(point[1], point[0] - _JOINTS[0][0][0])) / DEG_PER_PULSE

    def residual(q):
        pose = camera_pose(np.concatenate([q, [500.0]]))
        c = pose[:3, :3].T @ (point - pose[:3, 3])
        length = np.linalg.norm(c)
        aim = unproject(wanted[0], wanted[1], 1.0, K)
        aim /= np.linalg.norm(aim)
        # direction error as a vector difference: also defined behind the camera
        return np.concatenate([1000 * (c / max(length, 1e-9) - aim)[:2], w * (q - reference)])

    e = residual(q)
    for _ in range(80):
        jacobian = np.stack([(residual(q + d) - e) for d in np.eye(4)], 1)
        step = np.linalg.solve(jacobian.T @ jacobian + 1e-8 * np.eye(4), -jacobian.T @ e)
        q = np.clip(q + step * min(1.0, 40 / max(1e-9, np.abs(step).max())), SERVO_MIN, SERVO_MAX)
        e = residual(q)
        if np.abs(step).max() < 0.002:
            break
    pose = camera_pose(np.concatenate([q, [500.0]]))
    c = pose[:3, :3].T @ (point - pose[:3, 3])
    if c[2] < 1.0:
        return q, float('inf')
    return q, float(np.linalg.norm(np.array(_to_pixel(c, K)) - wanted))


def collision(pulses, tip_reach=None, floor_z=FLOOR_Z, floor_margin=3.0, chassis_margin=5.0):
    """Reason why this pose touches the floor or the robot itself, or None.

    tip_reach: distance of the fingertips from the gripper frame, default = the longest possible.
    Other objects in the surroundings are not known here.
    """
    gripper = gripper_pose(pulses)
    reach = _TIP_DISTANCE[0] if tip_reach is None else tip_reach
    tip = gripper @ np.array([reach, 0, _TIP_SIDE, 1.0])
    points = np.concatenate([(_PALM @ gripper.T)[:, :3],
                             (_HOUSING @ (link_pose(pulses, 4) @ _CAMERA_HOUSING).T)[:, :3], tip[None, :3]])
    if points[:, 2].min() < floor_z + floor_margin - 0.5:
        return 'touches the floor'
    for x, y, z in np.concatenate([points, (_FINGERS @ gripper.T)[:, :3]]):
        front = next((f for top, f in _CHASSIS_FRONT if z < top), None)
        if front is not None and x < front + chassis_margin and abs(y) < _CHASSIS_HALF_WIDTH:
            return 'touches the robot'
    return None
