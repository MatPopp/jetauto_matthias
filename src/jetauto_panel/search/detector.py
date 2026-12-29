#!/usr/bin/env python3
# encoding: utf-8
"""Outlines from the neural network, measured with the depth image. (No ROS and no robot motion in here.)

    detector = Detector()                                    # some seconds, needs torch: the system Python
    finds = detector.finds(rgb_bgr, View(depth_mm, K, servo_pulses))

YOLOE-26s without words: the best of the ways in reports/detection/README.md. Its names are of no use, only the outlines.
"""
import os
import sys

import cv2
import numpy as np

from jetauto_panel.search.finder import CONTAINER, LOW_BOX, LOWEST, OBJECT, concave, describe, flat_thing, measured_close, without_background

MODELS = os.path.expanduser('~/third_party/search_models')
WEIGHTS = 'yoloe-26s-seg-pf.pt'
SURE = 0.15                  # the network's own score
HIGH = 40.0                  # mm, what begins this high does not stand on the floor


def measure(regions, view, rgb=None, holding=False):
    """Finds from (mask, score, label), one per thing. rgb: the color image (BGR), for flat things. holding: see flat_thing()."""
    finds = []
    for mask, score, label in regions:
        if np.count_nonzero(mask) < 25 or not (mask & view.valid).any():
            continue
        find = describe(mask, view, float(score), label, in_color=True, loose=True)
        if np.percentile(view.height[mask & view.valid], 5) > HIGH:
            find.kind, find.why = None, 'not on the floor'
        if find.kind == CONTAINER and find.height < LOW_BOX and concave(mask):
            find.kind, find.why = None, 'unclear'
        if find.kind == CONTAINER:
            without_background(find, view)
        finds.append(find)
    finds = thin_out(finds)
    for find in finds:
        if find.kind == OBJECT:
            find.extra['close'] = measured_close(find, view)
            find.extra['flat'] = rgb is not None and find.height < LOWEST and flat_thing(find, view, rgb, holding)
    return finds


def thin_out(finds, first=()):
    """One find per thing. Parts of a container or of a closed box are none of their own."""
    kept = list(first)
    for find in sorted(finds, key=lambda f: (f.kind != CONTAINER, f.why != 'closed', -f.score)):
        size = np.count_nonzero(find.mask)
        for other in kept:
            if other.kind is None and other.why != 'closed':
                continue
            common = np.count_nonzero(find.mask & other.mask)
            if common > 0.6 * size or common > 0.6 * np.count_nonzero(other.mask):
                break
        else:
            kept.append(find)
    return kept


class Detector:
    def __init__(self):
        path = os.path.join(MODELS, WEIGHTS)
        if not os.path.exists(path):
            raise FileNotFoundError(f'{path} is missing, see reports/detection/README.md')
        # The robot's own ultralytics (8.4.8) gives nonsense with this network
        sys.path.insert(0, os.path.join(MODELS, 'py'))
        os.environ.update(YOLO_CONFIG_DIR=os.path.join(MODELS, 'settings'), YOLO_OFFLINE='true', YOLO_AUTOINSTALL='false')
        from ultralytics import YOLOE
        self.model = YOLOE(path)
        self.regions(np.zeros((400, 640, 3), np.uint8))          # the first image takes seconds

    def regions(self, rgb):
        r = self.model.predict(rgb, device=0, verbose=False, save=False, conf=SURE, retina_masks=True)[0]
        if r.masks is None:
            return []
        h, w = rgb.shape[:2]
        masks = [cv2.resize(m.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0
                 for m in r.masks.data.cpu().numpy()]
        return list(zip(masks, r.boxes.conf.cpu().numpy(), (r.names[int(c)] for c in r.boxes.cls)))

    def finds(self, rgb, view, holding=False):
        return measure(self.regions(rgb), view, rgb, holding)
