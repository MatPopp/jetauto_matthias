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
from jetauto_panel.tracking import object_tracker as tracking
from jetauto_panel.arm.mover import Refused
from jetauto_panel.grip.action import Action

MAX_DISTANCE = 30.0          # mm between the clicked spot and the object
BACKGROUND_SHARE = 0.3       # of the image: a surface larger than that is not an object to choose


def nearest_object(labels, pixel, mm_per_pixel, max_mm=MAX_DISTANCE):
    """The object (index in `labels`: index + 1 per pixel, 0 = none) nearest to `pixel`.

    Surfaces that fill more than BACKGROUND_SHARE of the image are left out.
    mm_per_pixel: {index: mm per pixel at that object} or a number. Returns (index, distance in mm) of the nearest
    one, or (None, None) if there is no object at all; the caller compares the distance with max_mm.
    """
    # The floor or a table is found as an "object" too. It fills the image and would be "at" every clicked spot
    background = np.nonzero(np.bincount(labels.ravel()) > BACKGROUND_SHARE * labels.size)[0]
    labels = np.where(np.isin(labels, background), 0, labels)
    rows, cols = np.nonzero(labels)
    if not len(rows):
        return None, None
    d = np.hypot(cols - pixel[0], rows - pixel[1])
    best_index, best = None, None
    for index in np.unique(labels[rows, cols]):
        mine = labels[rows, cols] == index
        scale = mm_per_pixel.get(int(index) - 1, 1.0) if isinstance(mm_per_pixel, dict) else mm_per_pixel
        distance = float(d[mine].min()) * scale
        if best is None or distance < best:
            best_index, best = int(index) - 1, distance
    return best_index, best


def object_at(grip, follower, point):
    """Index (in grip.plans) of the object at `point` (base_link) in the newest image of the grip widget."""
    scene = grip.scene
    labels = cv2.imread(os.path.join(scene['folder'], 'labels.png'), cv2.IMREAD_UNCHANGED)
    if labels is None:
        raise Refused('The grip suggestion gave no object image (is grip/suggestion_node.py up to date?)')
    size = (labels.shape[1], labels.shape[0])
    pixel = tracking.project(point, grip.image_pulses, follower.K, size)
    if pixel is None:
        raise Refused('The clicked spot is behind the camera')
    scale = {p.grip['object_index']: p.grip['depth'] / scene['fx'] for p in grip.plans}
    found, distance = nearest_object(labels, pixel, scale)
    if found is None:
        raise Refused('No object in the image')
    if distance > MAX_DISTANCE:
        raise Refused(f'Nothing found at the clicked spot: the nearest object is {distance / 10:.0f} cm away '
                      f'(more than {MAX_DISTANCE / 10:.0f} cm)')
    for i, plan in enumerate(grip.plans):
        if plan.grip['object_index'] == found:
            return i
    raise Refused('The object at the clicked spot has no grip')


class GripObject(Action):

    def __init__(self, grip_widget, driver, follower):
        super().__init__(follower)
        self.grip, self.driver, self.follower = grip_widget, driver, follower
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
        threading.Thread(target=self.after_drive, daemon=True).start()

    def after_drive(self):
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
