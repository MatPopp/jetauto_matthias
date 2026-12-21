#!/usr/bin/env python3
# encoding: utf-8
"""Follow a clicked object in the camera image, and remember where it is in the world. (No ROS, no robot motion.)

Two independent parts:

- `TemplateTracker`: finds a small picture of the object again in each new camera image (template matching).
- `Target`: the position of the object in the `odom` frame (it stays where it is while the robot drives). From it,
  the pixel where the object should be is calculated for any robot pose and arm pose (`predict`).

The camera image itself loses the object when something covers it, when it is out of view or moves too fast
(blur). Then the prediction from odometry is what is shown.
"""
import math
from dataclasses import dataclass

import cv2
import numpy as np

from jetauto_panel.arm import geometry as geo

SEEN, LOST = 'seen', 'lost'


# ---------------------------------------------------------------------------------------------- odom <-> base_link

@dataclass
class OdomPose:
    """Pose of the robot in the odom frame: x, y in mm, yaw in radians."""
    x: float
    y: float
    yaw: float

    @classmethod
    def from_message(cls, msg):
        """From a nav_msgs/Odometry message (metres, quaternion)."""
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return cls(p.x * 1000.0, p.y * 1000.0, yaw)


def base_to_odom(point, pose):
    """A point (x forward, y left, z up; mm) of base_link in the odom frame."""
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return (pose.x + c * point[0] - s * point[1], pose.y + s * point[0] + c * point[1], point[2])


def odom_to_base(point, pose):
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    dx, dy = point[0] - pose.x, point[1] - pose.y
    return (c * dx + s * dy, -s * dx + c * dy, point[2])


def project(point, pulses, K, image_size):
    """The pixel (u, v) where a point of base_link (mm) is seen with the arm at `pulses`.

    None if the point is behind the camera. The pixel may lie outside the image: check with `inside`.
    """
    pose = geo.camera_pose(pulses)
    in_camera = pose[:3, :3].T @ (np.asarray(point, float) - pose[:3, 3])
    if in_camera[2] < 50.0:
        return None
    return (K[0, 0] * in_camera[0] / in_camera[2] + K[0, 2], K[1, 1] * in_camera[1] / in_camera[2] + K[1, 2])


def inside(pixel, image_size, margin=0):
    return pixel is not None and margin <= pixel[0] < image_size[0] - margin and margin <= pixel[1] < image_size[1] - margin


class Target:
    """An object that lies still, in the odom frame."""

    def __init__(self, point_base, pose):
        self.point = base_to_odom(point_base, pose)

    def in_base(self, pose):
        return odom_to_base(self.point, pose)

    def predict(self, pose, pulses, K, image_size):
        """Pixel where the object should be, or None if it is behind the camera."""
        return project(self.in_base(pose), pulses, K, image_size)

    def move_towards(self, point_base, pose, share=0.3, max_jump=80.0):
        """Corrects the position with a new measurement; a jump of more than max_jump mm is not believed."""
        new = base_to_odom(point_base, pose)
        if math.dist(new, self.point) > max_jump:
            return False
        self.point = tuple(o + share * (n - o) for o, n in zip(self.point, new))
        return True


# --------------------------------------------------------------------------------------------- template matching

@dataclass
class Found:
    state: str                  # SEEN or LOST
    pixel: tuple = None         # (u, v) of the middle of the object, SEEN only
    score: float = 0.0          # 1 = identical picture


class TemplateTracker:
    """Finds the clicked picture again.

    The template is replaced by the newest picture of the object as long as the match is very good, so that the
    object may slowly change its size and angle while the robot drives. The very first picture is kept as well.
    """
    HALF = 24                   # template = 48 x 48 pixels around the click
    NEAR = 90                   # search this far (pixels) around the predicted pixel first
    SCORE_NEAR = 0.60           # accepted match close to where it is expected
    SCORE_ANYWHERE = 0.78       # accepted match anywhere in the image (stricter: it may be something else)
    SCORE_RENEW = 0.85

    def __init__(self, image, u, v, half=HALF):
        gray = self.gray(image)
        self.half = half
        self.last = (float(u), float(v))
        self.first = self.cut(gray, u, v)
        if self.first is None:
            raise ValueError('The spot is too close to the image border to follow it')
        self.template = self.first

    @staticmethod
    def gray(image):
        return image if image.ndim == 2 else cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)

    def cut(self, gray, u, v):
        u, v, h = int(round(u)), int(round(v)), self.half
        if u - h < 0 or v - h < 0 or u + h > gray.shape[1] or v + h > gray.shape[0]:
            return None
        return gray[v - h:v + h, u - h:u + h].copy()

    def update(self, image, expected=None):
        """Looks for the object in a new image. `expected`: pixel from odometry, or None."""
        gray = self.gray(image)
        centre = expected if expected is not None else self.last
        found = self.search(gray, centre, self.NEAR, self.SCORE_NEAR)
        if found is None:
            found = self.search(gray, None, None, self.SCORE_ANYWHERE)
        if found is None:
            return Found(LOST)
        (u, v), score = found
        self.last = (u, v)
        if score >= self.SCORE_RENEW:
            fresh = self.cut(gray, u, v)
            if fresh is not None:
                self.template = fresh
        return Found(SEEN, (u, v), score)

    def search(self, gray, centre, radius, threshold):
        """Best match of the newest, else of the first picture. (pixel, score) or None."""
        x0, y0, x1, y1 = 0, 0, gray.shape[1], gray.shape[0]
        if centre is not None:
            x0, y0 = max(0, int(centre[0] - radius) - self.half), max(0, int(centre[1] - radius) - self.half)
            x1, y1 = min(x1, int(centre[0] + radius) + self.half), min(y1, int(centre[1] + radius) + self.half)
        area = gray[y0:y1, x0:x1]
        best = None
        for template in (self.template, self.first):
            if area.shape[0] < template.shape[0] or area.shape[1] < template.shape[1]:
                return None
            scores = cv2.matchTemplate(area, template, cv2.TM_CCOEFF_NORMED)
            _, score, _, (mx, my) = cv2.minMaxLoc(scores)
            if best is None or score > best[1]:
                best = ((x0 + mx + self.half, y0 + my + self.half), float(score))
            if best[1] >= threshold:
                break
            if template is self.first:
                break
        return best if best is not None and best[1] >= threshold else None
