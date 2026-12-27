#!/usr/bin/env python3
# encoding: utf-8
"""Compares the ways to find objects and containers on the test scenes, writes tables and pictures.

    .venv/bin/python scripts/compare_detectors.py [--cache FOLDER] [--models]

--models runs the neural networks again (about 5 minutes, scripts/run_models.py), otherwise their saved masks in the
cache folder are used. Results: reports/detection/results.md, results.json and one picture per way.
All regions, whoever found them, are measured by search/finder.py: position, size, height, open or not.
"""
import argparse
import json
import os
import subprocess
import sys
import time

import cv2
import numpy as np

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, os.path.join(ROOT, 'src'))
sys.path.insert(0, os.path.join(ROOT, 'scripts'))
from jetauto_panel.grip.suggestion import load_scene                                    # noqa: E402
from jetauto_panel.search.detector import thin_out                                  # noqa: E402
from jetauto_panel.search.finder import CONTAINER, OBJECT, describe, find_things        # noqa: E402
from jetauto_panel.search.floor import FAR, View                                        # noqa: E402
from run_models import FURNITURE, OBJECTS                                               # noqa: E402

SCENES = ['floor_objects_scene', 'touching_scene', 'container_scene', 'flat_scene', 'closed_box_scene', 'wall_scene',
          'empty_scene', 'views_1_scene', 'views_2_scene', 'views_3_scene']
MODELS = ['yolo26s', 'fastsam_s', 'mobile_sam', 'yoloe_26s_free', 'yoloe_26s_words']
WAYS = {'floor': 'A. Floor fit', 'yolo26s': 'B. YOLO26s', 'fastsam_s': 'C. FastSAM-s', 'mobile_sam': 'C. MobileSAM',
        'yoloe_26s_free': 'D. YOLOE-26s, no words', 'yoloe_26s_words': 'D. YOLOE-26s, words',
        'floor+fastsam_s': 'A + FastSAM-s', 'floor+mobile_sam': 'A + MobileSAM',
        'floor+yoloe_26s_free': 'A + YOLOE-26s, no words', 'floor+yoloe_26s_words': 'A + YOLOE-26s, words'}
MATCH = 0.3                # a find belongs to a thing if they share this much of their common area
NEAR, MIDDLE = 1000, 1500  # mm, limits of the distance table
COCO_FURNITURE = {'couch', 'chair', 'bed', 'dining table', 'tv', 'refrigerator', 'potted plant', 'bench', 'toilet'}


def read_scene(name):
    folder = os.path.join(ROOT, 'data', name)
    rgb, depth, K = load_scene(folder)
    with open(os.path.join(folder, 'servos.json')) as f:
        servos = json.load(f)
    view = View(depth.astype(float), K, [servos[str(i)] for i in range(1, 6)])
    with open(os.path.join(folder, 'truth.json')) as f:
        things = json.load(f)['things']
    for thing in things:
        mask = np.zeros(depth.shape, np.uint8)
        cv2.fillPoly(mask, [np.array(thing['outline'])], 1)
        thing['mask'] = mask > 0
        if thing['kind'] != 'ignore':
            thing['find'] = describe(thing['mask'], view, in_color=True, loose=True)
    return rgb, depth.astype(float), K, servos, view, things


def model_finds(data, scene, model, view):
    shape = view.depth.shape
    masks = np.unpackbits(data[f'{scene}/masks'], axis=-1, count=shape[1]).astype(bool)
    finds = []
    for mask, box, score, label in zip(masks, data[f'{scene}/boxes'], data[f'{scene}/scores'], data[f'{scene}/labels']):
        label = str(label)
        if label in FURNITURE or (model == 'yolo26s' and label in COCO_FURNITURE):
            continue
        if not mask.any():                               # boxes only: what stands out in the box
            x0, y0, x1, y1 = box.astype(int)
            inside = np.zeros(shape, bool)
            inside[y0:y1, x0:x1] = True
            mask = inside & (~view.valid | (np.nan_to_num(view.height) > 5))
        if np.count_nonzero(mask) < 25 or not (mask & view.valid).any():
            continue
        known = model == 'yoloe_26s_words' and label in OBJECTS
        named = model.startswith('yoloe')                # FastSAM and MobileSAM outline floorboards as well
        find = describe(mask, view, float(score), label, OBJECT if known else None, in_color=named, loose=True)
        heights = view.height[mask & view.valid]
        if np.percentile(heights, 5) > 40:               # does not stand on the floor
            find.kind, find.why = None, 'not on the floor'
        # Without a name for it, a flat region is a floorboard, a shadow or a reflection
        if not named and find.kind == OBJECT and find.height < 6 and (~view.valid[mask]).mean() < 0.3:
            find.kind, find.why = None, 'flat'
        finds.append(find)
    return thin_out(finds)


def judge(finds, things):
    """What is right and wrong with the finds that would be noted."""
    r = dict(found=0, missed=[], false=0, double=0, wrong=0, closed_noted=0, merged=0, open_wrong=[], errors=[],
             cut_found=0, cut=0, by_distance={}, objects=[0, 0], containers=[0, 0])
    real = [t for t in things if t['kind'] != 'ignore']
    taken = {}
    for find in (f for f in finds if f.kind):
        size = np.count_nonzero(find.mask)
        common = [np.count_nonzero(find.mask & t['mask']) for t in real]
        share = [c / (size + np.count_nonzero(t['mask']) - c) for c, t in zip(common, real)]
        covered = [t for c, t in zip(common, real) if c > 0.5 * np.count_nonzero(t['mask'])]
        r['merged'] += len(covered) > 1
        best = int(np.argmax(share)) if share else None
        if best is None or share[best] < MATCH:
            if not common or max(common) < 0.5 * size:
                r['false'] += 1
                find.extra['verdict'] = 'false'
            else:                                         # a part of a thing, or too much around it
                r['wrong'] += 1
                find.extra['verdict'] = 'part'
            continue
        thing = real[best]
        if thing.get('open') is False:
            r['closed_noted'] += 1
            find.extra['verdict'] = 'closed'
        elif find.kind != thing['kind']:
            r['wrong'] += 1
            find.extra['verdict'] = 'wrong kind'
        elif id(thing) in taken:
            r['double'] += 1
            find.extra['verdict'] = 'double'
        else:
            taken[id(thing)] = find
            find.extra['verdict'] = 'right'
    for thing in real:
        if thing.get('open') is False or not np.isfinite(thing['find'].distance) or thing['find'].distance > FAR:
            continue
        ok = id(thing) in taken
        if thing.get('cut_off') or thing.get('hidden_partly'):
            r['cut'] += 1
            r['cut_found'] += ok
            continue
        group = r['objects' if thing['kind'] == OBJECT else 'containers']
        group[0] += ok
        group[1] += 1
        d = thing['find'].distance
        cell = r['by_distance'].setdefault('near' if d < NEAR else 'middle' if d < MIDDLE else 'far', [0, 0])
        cell[0] += ok
        cell[1] += 1
        if ok:
            r['found'] += 1
            a, b = taken[id(thing)], thing['find']
            r['errors'].append((float(np.hypot(a.center[0] - b.center[0], a.center[1] - b.center[1])),
                                abs(a.size[0] - b.size[0])))
        else:
            r['missed'].append(thing['name'])
    return r


COLORS = {'right': (0, 220, 0), 'false': (0, 0, 255), 'part': (0, 140, 255), 'wrong kind': (0, 140, 255),
          'closed': (0, 0, 255), 'double': (0, 140, 255)}


def draw(rgb, finds, things, title):
    image = rgb.copy()
    for thing in things:
        if thing['kind'] != 'ignore' and thing.get('open') is not False:
            cv2.polylines(image, [np.array(thing['outline'])], True, (255, 255, 255), 1)
    for find in finds:
        if not find.kind:
            continue
        color = COLORS[find.extra['verdict']]
        layer = image.copy()
        layer[find.mask] = color
        image = cv2.addWeighted(layer, 0.4, image, 0.6, 0)
        outline = cv2.findContours(find.mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        cv2.drawContours(image, outline, -1, color, 1)
        x, y = max(outline, key=len).min(axis=0)[0]
        text = ('C' if find.kind == CONTAINER else 'o') + (f' {find.label}' if find.label else '')
        for c, w in (((0, 0, 0), 3), ((255, 255, 255), 1)):
            cv2.putText(image, text, (int(x), max(10, int(y) - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.38, c, w, cv2.LINE_AA)
    cv2.rectangle(image, (0, 384), (300, 400), (0, 0, 0), -1)
    cv2.putText(image, title, (4, 396), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1, cv2.LINE_AA)
    return image


def add_up(results):
    total = dict(found=0, false=0, double=0, wrong=0, closed_noted=0, merged=0, cut_found=0, cut=0)
    total.update(objects=[0, 0], containers=[0, 0], by_distance={}, errors=[])
    for r in results:
        for key in ('found', 'false', 'double', 'wrong', 'closed_noted', 'merged', 'cut_found', 'cut'):
            total[key] += r[key]
        for key in ('objects', 'containers'):
            total[key] = [a + b for a, b in zip(total[key], r[key])]
        for key, cell in r['by_distance'].items():
            total['by_distance'][key] = [a + b for a, b in zip(total['by_distance'].get(key, [0, 0]), cell)]
        total['errors'] += r['errors']
    return total


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cache', default=os.path.expanduser('~/.cache/jetauto_search'))
    parser.add_argument('--models', action='store_true')
    options = parser.parse_args()
    out = os.path.join(ROOT, 'reports', 'detection')
    os.makedirs(out, exist_ok=True)
    os.makedirs(options.cache, exist_ok=True)
    if options.models:
        for model in MODELS:                              # one after the other: they share the GPU
            subprocess.run(['/usr/bin/python3', os.path.join(ROOT, 'scripts', 'run_models.py'), options.cache, model,
                            *SCENES], check=True)
    data = {}
    for model in MODELS:
        path = os.path.join(options.cache, f'{model}.npz')
        if os.path.exists(path):
            with np.load(path) as f:
                data[model] = {k: f[k] for k in f.files}
        else:
            print(f'{model} left out: not run yet')
    ways = [w for w in WAYS if all(p == 'floor' or p in data for p in w.split('+'))]
    results, pictures, times = {w: {} for w in ways}, {w: [] for w in ways}, {w: [] for w in ways}
    for scene in SCENES:
        rgb, depth, K, servos, view, things = read_scene(scene)
        pulses = [servos[str(i)] for i in range(1, 6)]
        floor_times = []
        for _ in range(5):
            started = time.perf_counter()
            base = find_things(View(depth, K, pulses))
            floor_times.append((time.perf_counter() - started) * 1e3)
        for way in ways:
            parts = way.split('+')
            model = parts[-1]
            started = time.perf_counter()
            if way == 'floor':
                finds = thin_out(base)
            else:
                finds = model_finds(data[model], scene, model, view)
                if len(parts) == 2:                       # the network first, the floor fit adds what it did not see
                    finds = thin_out(base, finds)
            measured = (time.perf_counter() - started) * 1e3
            each = np.array(floor_times)
            if model != 'floor':
                each = np.resize(data[model][f'{scene}/times'], 12) + measured + \
                    (np.median(floor_times) if len(parts) == 2 else 60)         # 60: the floor is needed in any case
            times[way] += list(each)
            for f in finds:
                f.extra = dict(f.extra)
            r = results[way][scene] = judge(finds, things)
            pictures[way].append(draw(rgb, finds, things, f'{scene}: {r["found"]} right, {len(r["missed"])} missed, '
                                                          f'{r["false"]} false'))
    lines = ['| Way | Objects found | Containers found | Cut off ones found | False | Closed box noted | Part or wrong kind | '
             'Double | Merged | Position (median) | Time per image (slowest) | GPU memory |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|']
    distance = ['| Way | below 1 m | 1 to 1.5 m | 1.5 to 2 m |', '|---|---|---|---|']
    of = lambda c: f'{c[0]} of {c[1]}'
    summary = {}
    for way in ways:
        t = add_up(results[way].values())
        model = way.split('+')[-1]
        memory = '-' if model == 'floor' else f'{float(data[model]["gpu_mb"]):.0f} MB'
        error = np.median([e[0] for e in t['errors']]) / 10 if t['errors'] else float('nan')
        lines.append(f'| {WAYS[way]} | {of(t["objects"])} | {of(t["containers"])} | {t["cut_found"]} of {t["cut"]} | '
                     f'{t["false"]} | {t["closed_noted"]} | {t["wrong"]} | {t["double"]} | {t["merged"]} | {error:.1f} cm | '
                     f'{np.median(times[way]):.0f} ms ({max(times[way]):.0f}) | {memory} |')
        distance.append(f'| {WAYS[way]} | ' + ' | '.join(of(t['by_distance'].get(k, [0, 0]))
                                                         for k in ('near', 'middle', 'far')) + ' |')
        summary[way] = {'time_ms': float(np.median(times[way])),
                        'scenes': {s: {k: v for k, v in r.items() if k != 'errors'} for s, r in results[way].items()}}
        rows = [np.hstack(pictures[way][i:i + 2]) for i in range(0, len(SCENES), 2)]
        cv2.imwrite(os.path.join(out, way.replace('+', '_and_') + '.jpg'), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 82])
    with open(os.path.join(out, 'results.md'), 'w') as f:
        f.write('# Results\n\nWritten by `scripts/compare_detectors.py`.\n\n' + '\n'.join(lines) + '\n\n## By distance\n\n' +
                '\n'.join(distance) + '\n')
    with open(os.path.join(out, 'results.json'), 'w') as f:
        json.dump(summary, f, indent=1)
    print('\n'.join(lines + [''] + distance))


if __name__ == '__main__':
    main()
