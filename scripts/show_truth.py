#!/usr/bin/env python3
# encoding: utf-8
"""Draws the known answers of test scenes (data/NAME/truth.json) into their pictures, to check them by eye.

    .venv/bin/python scripts/show_truth.py OUTPUT_FOLDER [NAME ...]        (without a name: all scenes that have some)
"""
import json
import os
import sys

import cv2
import numpy as np

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data')
COLORS = {'object': (0, 255, 0), 'container': (255, 160, 0), 'closed': (60, 60, 255),
          'ignore': (150, 150, 150)}      # BGR; closed: a container with "open": false, not to be noted


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    os.makedirs(sys.argv[1], exist_ok=True)
    names = sys.argv[2:] or sorted(n for n in os.listdir(DATA) if os.path.exists(os.path.join(DATA, n, 'truth.json')))
    for name in names:
        image = cv2.resize(cv2.imread(os.path.join(DATA, name, 'rgb.png')), None, fx=2, fy=2)
        with open(os.path.join(DATA, name, 'truth.json')) as f:
            things = json.load(f)['things']
        for thing in things:
            color, points = COLORS['closed' if thing.get('open') is False else thing['kind']], np.array(thing['outline']) * 2
            cv2.polylines(image, [points], True, color, 2, cv2.LINE_AA)
            x, y = points.min(axis=0)
            for c, width in (((0, 0, 0), 4), (color, 1)):
                cv2.putText(image, thing['name'], (int(x), max(14, int(y) - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, c,
                            width, cv2.LINE_AA)
        path = os.path.join(sys.argv[1], f'{name}.jpg')
        cv2.imwrite(path, image, [cv2.IMWRITE_JPEG_QUALITY, 85])
        print(path)


if __name__ == '__main__':
    main()
