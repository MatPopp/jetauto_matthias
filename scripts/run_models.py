#!/usr/bin/env python3
# encoding: utf-8
"""Runs the neural networks of the comparison on test scenes and saves their masks. Called by compare_detectors.py.

    python3 scripts/run_models.py OUTPUT_FOLDER MODEL SCENE ...        (system Python: torch and ultralytics are there)

Writes MODEL.npz: for every scene packed masks, boxes, scores, labels and the times in ms. The weights are in
~/third_party/search_models, see reports/detection/README.md.
"""
import os
import resource
import sys
import time

import cv2
import numpy as np

MODELS = os.path.expanduser('~/third_party/search_models')
sys.path.insert(0, os.path.join(MODELS, 'py'))          # ultralytics 8.4.263: YOLOE-26 gives nonsense with the robot's 8.4.8
os.environ.update(YOLO_CONFIG_DIR=os.path.join(MODELS, 'settings'), YOLO_OFFLINE='true', YOLO_AUTOINSTALL='false')
DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data')
CONTAINERS = ['cardboard box', 'bowl', 'storage box', 'basket', 'fabric storage bin', 'pan']
OBJECTS = ['toy', 'ball', 'toy cube', 'wooden block', 'screwdriver', 'pen', 'remote control', 'tube of cream',
           'plastic bag', 'cat toy', 'small object']
FURNITURE = ['sofa', 'cabinet', 'table', 'radiator', 'christmas tree', 'chair']
REPEAT = 12                # times each image runs for the timing


def load(name):
    import torch
    from ultralytics import SAM, YOLO, YOLOE, FastSAM
    if name == 'yolo26s':
        return YOLO(os.path.expanduser('~/third_party/yolo/yolo26/yolo26s.pt')), dict(conf=0.25)
    if name == 'fastsam_s':
        return FastSAM(f'{MODELS}/FastSAM-s.pt'), dict(conf=0.3, iou=0.7, retina_masks=True)
    if name == 'mobile_sam':
        return SAM(f'{MODELS}/mobile_sam.pt'), {}
    if name == 'yoloe_26s_free':
        return YOLOE(f'{MODELS}/yoloe-26s-seg-pf.pt'), dict(conf=0.15, retina_masks=True)
    if name == 'yoloe_26s_words':
        model, words = YOLOE(f'{MODELS}/yoloe-26s-seg.pt'), CONTAINERS + OBJECTS + FURNITURE
        saved = f'{MODELS}/words.pt'           # the text encoder is large and only needed when the words change
        data = torch.load(saved, weights_only=True) if os.path.exists(saved) else {}
        if data.get('words') != words:
            here = os.getcwd()
            os.chdir(MODELS)                   # it looks for mobileclip2_b.ts here
            data = {'words': words, 'vectors': model.get_text_pe(words).cpu()}
            os.chdir(here)
            torch.save(data, saved)
        model.set_classes(words, data['vectors'])
        return model, dict(conf=0.12, retina_masks=True)
    raise SystemExit(f'unknown model {name}')


def main(folder, name, scenes):
    import torch
    model, options = load(name)
    options = dict(device=0, verbose=False, save=False, **options)
    result = {}
    for number, scene in enumerate(scenes):
        image = cv2.imread(os.path.join(DATA, scene, 'rgb.png'))
        if number == 0:
            for _ in range(3):
                model.predict(image, **options)
        times = []
        for _ in range(1 if name == 'mobile_sam' else REPEAT):
            started = time.perf_counter()
            r = model.predict(image, **options)[0]
            torch.cuda.synchronize()
            times.append((time.perf_counter() - started) * 1e3)
        h, w = image.shape[:2]
        n = 0 if r.boxes is None else len(r.boxes)
        masks = np.zeros((n, h, w), bool)
        if r.masks is not None:
            for i, m in enumerate(r.masks.data.cpu().numpy()):
                masks[i] = cv2.resize(m.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0
        result[f'{scene}/masks'] = np.packbits(masks, axis=-1)
        result[f'{scene}/boxes'] = r.boxes.xyxy.cpu().numpy() if n else np.zeros((0, 4))
        result[f'{scene}/scores'] = r.boxes.conf.cpu().numpy() if n else np.zeros(0)
        result[f'{scene}/labels'] = np.array([r.names[int(c)] for c in r.boxes.cls] if n else [], str)
        result[f'{scene}/times'] = np.array(times)
    result['gpu_mb'] = np.array(torch.cuda.max_memory_reserved() / 1e6)
    result['ram_mb'] = np.array(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1e3)
    np.savez_compressed(os.path.join(folder, f'{name}.npz'), **result)
    every = np.concatenate([result[f'{s}/times'] for s in scenes])
    print(f'{name}: median {np.median(every):.0f} ms, slowest {every.max():.0f} ms, GPU memory '
          f'{result["gpu_mb"]:.0f} MB, {sum(len(result[f"{s}/scores"]) for s in scenes)} regions')


if __name__ == '__main__':
    if len(sys.argv) < 4:
        sys.exit(__doc__)
    main(sys.argv[1], sys.argv[2], sys.argv[3:])
