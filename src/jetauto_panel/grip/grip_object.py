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
from jetauto_panel.grip.grip_widget import Refused

MAX_DISTANCE = 30.0          # mm between the clicked spot and the object


def nearest_object(labels, pixel, mm_per_pixel, max_mm=MAX_DISTANCE):
    """The object (index in `labels`: index + 1 per pixel, 0 = none) nearest to `pixel`.

    mm_per_pixel: {index: mm per pixel at that object} or a number. Returns (index, distance in mm) of the nearest
    one, or (None, None) if there is no object at all; the caller compares the distance with max_mm.
    """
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


class GripObject:
    SETTLE = 0.15            # s the robot has to stand still before the image (the odometry twist is checked as well)

    def __init__(self, grip_widget, driver, follower):
        self.grip, self.driver, self.follower = grip_widget, driver, follower
        self.on_text = lambda text: None       # what is happening / how it ended
        self.phase = ''
        self.arrived_at = None

    def start(self):
        """Raises RuntimeError with the reason if it cannot start."""
        if self.grip.busy.locked():
            raise RuntimeError('the arm is busy with a grip action')
        if self.driver.running:
            raise RuntimeError('already driving')
        self.phase = 'driving'
        self.driver.start(after=self.arrived)

    def stop(self):
        self.driver.stop('STOP')
        self.grip.stop()

    # ------------------------------------------------------------------

    def arrived(self, reason, ok):
        if not ok:
            self.phase = ''
            self.on_text(f'Grip Object: not gripped, the drive ended: {reason}')
            return
        self.phase = 'gripping'
        self.arrived_at = time.monotonic()
        self.on_text('Arrived. Waiting until everything stands still ...')
        threading.Thread(target=self.after_drive, daemon=True).start()

    def after_drive(self):
        if self.driver.thread is not None:
            self.driver.thread.join(3.0)
        self.grip.run('Grip Object', self.work)
        # run() returns at once; the work thread reports through on_text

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
        self.on_text(('Grip Object: ' if ok else 'Grip Object: not gripped. ') + str(text))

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

    def wait_until_still(self):
        end = time.monotonic() + 3.0
        # Counted from the arrival: moving the arm to the imaging position took part of that time already
        since = time.monotonic() - self.arrived_at if self.arrived_at else 0.0
        time.sleep(max(0.0, self.SETTLE - since))
        while time.monotonic() < end:
            twist = getattr(self.follower, 'twist', None)
            if twist is None or max(abs(twist[0]), abs(twist[1])) < 3.0 and abs(twist[2]) < 0.02:
                return
            time.sleep(0.03)
        raise Refused('The robot does not stand still')

    def choose(self):
        """Index (in grip.plans) of the object at the clicked spot. Raises Refused with the reason if there is none."""
        grip, follower = self.grip, self.follower
        if follower.target is None or follower.K is None or follower.pose is None:
            raise Refused('The place of the clicked spot is not known any more')
        scene = grip.scene
        labels = cv2.imread(os.path.join(scene['folder'], 'labels.png'), cv2.IMREAD_UNCHANGED)
        if labels is None:
            raise Refused('The grip suggestion gave no object image (is grip/suggestion_node.py up to date?)')
        point = follower.target.in_base(follower.pose)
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
                if plan.problem:
                    raise Refused(f'The object at the clicked spot cannot be gripped: {plan.problem}')
                return i
        raise Refused('The object at the clicked spot has no grip')
