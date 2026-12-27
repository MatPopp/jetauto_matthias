# Ways to find objects and containers: comparison

2026-12-27, 10 scenes from the robot's camera, 41 objects and 15 open containers that are completely in the picture,
15 more things that are cut off or partly hidden, 5 views of closed boxes, one empty floor.

## Recommendation

**YOLOE-26s without word prompts for the outlines, the depth camera for everything else** (position, size, height, open or
closed). It found 39 of 41 objects and 14 of 15 containers and invented nothing, in about 0.27 s per image with 0.3 GB of
GPU memory. One image per second is enough for the search mode.

The floor fit alone (no GPU) is the fallback: 26 of 41 and 12 of 15. It fails where things touch each other or are flat.
Adding it to YOLOE found nothing more and brought 5 false finds.

## Results

| Way | Objects | Containers | False finds | Things merged | Time per image | GPU memory | Pictures |
|---|---|---|---|---|---|---|---|
| A. Floor fit | 26 of 41 | 12 of 15 | 5 | 5 | 0.22 s | none | [floor](floor.jpg) |
| B. YOLO26s (on the robot) | 7 of 41 | 6 of 15 | 0 | 1 | 0.13 s | 0.1 GB | [yolo26s](yolo26s.jpg) |
| C. FastSAM-s | 33 of 41 | 14 of 15 | 28 | 3 | 0.53 s | 0.3 GB | [fastsam_s](fastsam_s.jpg) |
| C. MobileSAM | 33 of 41 | 13 of 15 | 57 | 5 | 11.4 s | 3.9 GB | [mobile_sam](mobile_sam.jpg) |
| **D. YOLOE-26s, no words** | **39 of 41** | **14 of 15** | **0** | 2 | 0.27 s | 0.3 GB | [yoloe_26s_free](yoloe_26s_free.jpg) |
| D. YOLOE-26s, words | 30 of 41 | 13 of 15 | 0 | 2 | 0.18 s | 0.2 GB | [yoloe_26s_words](yoloe_26s_words.jpg) |
| A + YOLOE, no words | 39 of 41 | 14 of 15 | 5 | 2 | 0.45 s | 0.3 GB | [picture](floor_and_yoloe_26s_free.jpg) |

No way noted a closed box as open. The other combinations, distances and cut off things: [results.md](results.md).
In the pictures: white = the known answer, green = right, orange = only a part or the wrong kind, red = false.

## The ways one by one

**A. Floor fit.** What rises above the fitted floor, cut at jumps in depth. Finds things of any kind, but a cube
that touches a box becomes part of it, the thin shaft of a screwdriver is invisible, and containers in front of furniture
are hard to separate.

**B. YOLO26s.** Knows 80 fixed kinds. Bowls and balls are among them, cardboard boxes and cubes are not.

**C. FastSAM and MobileSAM.** Outline everything without knowing what it is, floorboards and reflections too: hence the
false finds. MobileSAM was run in its "everything" mode, which takes 11 s here.

**D. YOLOE-26s.** Without words it chooses from its own long list of names. The outlines are very good, even of the blue pen
and the plastic bag, which hardly show in the depth image. **The names are not usable**: the bowl is a "bedpan", cubes are
"cowbell" or "duct tape". For the later classification something else is needed. With my list of words it found less,
although I knew what lies there when I wrote the list.

## Open at the top?

The check of "Put into" (`find_rim()`) called both closed boxes open. The new one looks along the lines of sight: do they go on
through the plane of the rim, or do they end on a lid? With the outlines drawn by hand it is right for all containers and closed
boxes that are completely visible (`tests/test_search_finder.py`). A box whose rim is less than 2.5 cm below the camera, or
that is too far away for a look inside, counts as unclear and is not noted.

## What was missed by the recommended way

- The orange ball that lies against the screwdriver, in two scenes: both become one thing.
- The organiser behind the box with flaps: its outline has the box in front of it.

## Limits of this comparison

- 10 scenes in one room, with few things that appear again and again. **The rules were adjusted on the same scenes**, so new scenes
  will turn out worse. The order of the ways is clear, the exact numbers are not.
- The known answers were outlined by hand and checked by the user. True sizes were not measured. The position column in
  results.md only compares with the hand-drawn outline measured by the same camera, it says nothing about the true position.
- Times are from the robot's computer **without the robot's programs running**, and vary by a factor of about 2 between runs.
  The recommended way was timed again with panel, bringup and the vendor's YOLO node running (6 scenes): network 50 ms (slowest 87),
  floor 55 ms, measuring the finds 212 ms, together about 0.32 s. The extra CPU and GPU load in operation is not measured yet.
- YOLOE is under the AGPL license, like the YOLO that is already on the robot: no matter for private use, but for passing it on.

## Do it again

`.venv/bin/python scripts/compare_detectors.py` uses the saved masks in `~/.cache/jetauto_search`, `--models` runs the networks
again (about 4 minutes). Weights and libraries (0.4 GB) are in `~/third_party/search_models`, nothing was added to the system
Python. YOLOE-26 without words gives nonsense with the robot's ultralytics 8.4.8; 8.4.263 is used from that folder.
