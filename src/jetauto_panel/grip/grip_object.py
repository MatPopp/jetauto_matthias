#!/usr/bin/env python3
# encoding: utf-8
""""Grip Object": drive to the clicked object, find the grips there, grip the object that was clicked.

    grip_object = GripObject(grip_widget, driver, follower)
    grip_object.start()           # after the follower follows the clicked object (see tracking/click_target_widget.py)

1. ApproachDriver drives there (as "Move Here"; STOP, joysticks, lidar etc. end it, then nothing else happens)
2. the robot and the arm are checked to stand still. The arm already looks at the object; only if it is too far from
   the imaging position it goes there first
3. "Find grips" (grip_widget.find_grips: image, grip suggestion)
4. the object nearest to the clicked spot is chosen, at most MAX_DISTANCE away; if there is none, or it cannot be
   gripped: the reason is shown and nothing is gripped
5. the existing "Grip" (grip_widget.grip)
"""
import os
import threading
import time

import cv2
import numpy as np

from jetauto_panel.arm import geometry as geo
from jetauto_panel.arm.mover import Refused
from jetauto_panel.grip import by_color
from jetauto_panel.grip.action import Action

MAX_DISTANCE = 30.0          # mm between the clicked spot and the object
BESIDE = 150.0               # mm: if nothing is at the spot, an object this near to it may be meant
ONE_THING = 40.0             # mm: pieces with smaller gaps between them are one object
BACKGROUND_SHARE = 0.3       # of the image: a surface larger than that is not an object to choose


class NothingThere(Refused):
    """The spot is in the image, but there is no object at it."""


def distances(labels, pixel, mm_per_pixel):
    """{index: mm from `pixel` to that object}. labels: index + 1 per pixel, 0 = none.

    Surfaces that fill more than BACKGROUND_SHARE of the image are left out.
    mm_per_pixel: {index: mm per pixel at that object} or a number.
    """
    # The floor or a table is found as an "object" too. It fills the image and would be "at" every clicked spot
    background = np.nonzero(np.bincount(labels.ravel()) > BACKGROUND_SHARE * labels.size)[0]
    labels = np.where(np.isin(labels, background), 0, labels)
    rows, cols = np.nonzero(labels)
    d = np.hypot(cols - pixel[0], rows - pixel[1])
    found = {}
    for index in np.unique(labels[rows, cols]):
        mine = labels[rows, cols] == index
        scale = mm_per_pixel.get(int(index) - 1, 1.0) if isinstance(mm_per_pixel, dict) else mm_per_pixel
        found[int(index) - 1] = float(d[mine].min()) * scale
    return found


def nearest_object(labels, pixel, mm_per_pixel):
    """(index, distance in mm) of the object nearest to `pixel`, (None, None) if there is none. See distances()."""
    return min(distances(labels, pixel, mm_per_pixel).items(), key=lambda f: f[1], default=(None, None))


def look_up(grip, follower, point):
    """What distances() needs to know about `point` (base_link) in the newest image of the grip widget."""
    labels = cv2.imread(os.path.join(grip.scene['folder'], 'labels.png'), cv2.IMREAD_UNCHANGED)
    if labels is None:
        raise Refused('The grip suggestion gave no object image (is grip/suggestion_node.py up to date?)')
    pixel = geo.project(point, grip.image_pulses, follower.K)
    if pixel is None:
        raise Refused('The clicked spot is behind the camera')
    return labels, pixel, {p.grip['object_index']: p.grip['depth'] / grip.scene['fx'] for p in grip.plans}


def is_hidden(grip, follower, point):
    """Are most depth readings missing around `point` (base_link) in the newest image? Then nobody can say that nothing lies there."""
    depth = cv2.imread(os.path.join(grip.scene['folder'], 'depth.png'), cv2.IMREAD_UNCHANGED)
    _, pixel, scale = look_up(grip, follower, point)
    if depth is None or not (depth > 0).any():
        return True
    return by_color.hidden(depth, pixel, float(np.median(depth[depth > 0])) / grip.scene['fx'])


def object_at(grip, follower, point, max_mm=MAX_DISTANCE):
    """Index (in grip.plans) of the object at `point` (base_link) in the newest image of the grip widget."""
    labels, pixel, scale = look_up(grip, follower, point)
    in_image = 0 <= pixel[0] < labels.shape[1] and 0 <= pixel[1] < labels.shape[0]
    Problem = NothingThere if in_image else Refused
    found, distance = nearest_object(labels, pixel, scale)
    if found is None:
        raise Problem('No object in the image')
    if distance > max_mm:
        raise Problem(f'Nothing found at the clicked spot: the nearest object is {distance / 10:.0f} cm away '
                      f'(more than {max_mm / 10:.0f} cm)')
    for i, plan in enumerate(grip.plans):
        if plan.grip['object_index'] == found:
            return i
    raise Refused('The object at the clicked spot has no grip')


def only_one_near(grip, follower, point):
    """(index in grip.plans, mm from `point`) of the only object near it, for when there is none at it. Raises Refused if
    there is none, more than one, or the arm cannot reach it from here."""
    labels, pixel, scale = look_up(grip, follower, point)
    near = {i: d for i, d in distances(labels, pixel, scale).items() if d <= BESIDE}
    if not near:
        raise Refused(f'no other object lies within {BESIDE / 10:.0f} cm')
    grown = np.zeros(labels.shape, np.uint8)
    usual = float(np.median(list(scale.values()))) if scale else 1.0
    for i in near:                                      # grown by half the gap: pieces of one thing then touch
        radius = max(1, round(ONE_THING / 2 / scale.get(i, usual)))
        disc = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1, 2 * radius + 1))
        grown |= cv2.dilate((labels == i + 1).astype(np.uint8), disc)
    things = cv2.connectedComponents(grown)[0] - 1
    if things > 1:
        raise Refused(f'{things} other objects lie within {BESIDE / 10:.0f} cm, it is not clear which one is meant')
    plans = [(near[p.grip['object_index']], i) for i, p in enumerate(grip.plans)
             if p.grip['object_index'] in near and not p.problem]
    if not plans:
        raise Refused('the arm cannot grip the object beside it from here')
    distance, index = min(plans)
    return index, distance


class GripObject(Action):

    def __init__(self, grip_widget, driver, follower):
        super().__init__(follower, grip_widget)
        self.driver, self.follower = driver, follower
        self.phase = ''

    def start(self):
        """Raises RuntimeError with the reason if it cannot start."""
        if self.grip.busy.locked():
            raise RuntimeError('the arm is busy with a grip action')
        if self.driver.running:
            raise RuntimeError('already driving')
        self.phase, self.last_text = 'driving', ''
        self.driver.start(after=self.arrived)

    def stop(self):
        self.driver.stop('STOP')
        self.grip.halt()

    # ------------------------------------------------------------------

    def arrived(self, reason, ok):
        if not ok:
            self.phase = ''
            self.say(f'Grip Object: not gripped, the drive ended: {reason}')
            return
        self.phase = 'gripping'
        self.arrived_at = time.monotonic()
        self.on_text('Arrived. Waiting until everything stands still ...')
        threading.Thread(target=self.take_the_arm, daemon=True).start()

    def take_the_arm(self):
        if self.driver.thread is not None:
            self.driver.thread.join(3.0)
        if not self.grip.run('Grip Object', self.work):      # returns at once, the work thread reports
            self.phase = ''
            self.say('Grip Object: not gripped, the arm is busy')

    def work(self):
        try:
            self.find_and_grip()
        except Exception as e:
            self.finish(f'{e}' if isinstance(e, Refused) else f'{type(e).__name__}: {e}', ok=False)
            raise
        else:
            self.finish(self.grip.status.object, ok=True)
        finally:
            self.phase = ''

    def finish(self, text, ok):
        self.say(('Grip Object: ' if ok else 'Grip Object: not gripped. ') + str(text))

    def find_and_grip(self):
        grip = self.grip
        grip.plans = []
        self.wait_until_still()
        if not grip.arm_waits_near_imaging():
            grip.go_imaging()
        self.on_text('Looking for grips ...')
        grip.find_grips()
        if not grip.plans:
            raise Refused('No object was found in the image')
        index = self.choose()
        grip.select.value = index
        self.on_text(f'Gripping object {index + 1} ...')
        grip.grip()

    def choose(self):
        """Index (in grip.plans) of the object at the clicked spot. Raises Refused with the reason if there is none.

        It may be out of reach (plan.problem): "Grip" then drives closer first.
        """
        follower = self.follower
        if follower.target is None or follower.K is None or follower.pose is None:
            raise Refused('The place of the clicked spot is not known any more')
        return object_at(self.grip, follower, follower.target.in_base(follower.pose))
