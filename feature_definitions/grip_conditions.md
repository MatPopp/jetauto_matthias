# Grip conditions

Rules for finding (1) things that could be gripped and (2) where to grip them, from one RGB image and one
depth image. The gripper approaches along the viewing direction of the camera (straight down when the camera
looks down).

The rules are implemented twice, with the same results (`tests/test_grip_suggestion_fast.py` compares them):

- `src/jetauto_panel/grip/suggestion_fast.py` is what the robot uses: 0.2 s for an image with 5 objects, made by scoring all
  finger positions of all angles with a few numpy operations instead of one Python call each, and by working on the
  objects in worker processes.
- `src/jetauto_panel/grip/suggestion.py` is the reference. It worked fine, but takes 1.3 s. It stays as the readable version to
  compare with.

All numbers are in `GripConfig` in `grip/suggestion.py`. The only difference: the reference scores the finger
positions in the order of a rough upper bound and stops after a fixed number, the fast version stops when none of the
rest can be better than the third best grip of the object that differs from the others. So it may find a better third
grip, never a worse one.

**Principles**

- Rules compare an object with its *own direct surroundings*. No background is assumed: it can be close, far
  away, tilted or not measurable at all.
- There is no minimum size. Only the sensor sets a limit: one pixel is 0.55 mm at 23 cm distance and 1.2 mm
  at 50 cm, the depth noise is about 0.6 mm.
- There is always an answer. The best spot is returned even if it breaks rules, and is marked as such.

## A. What could be an object

1. It is a continuous surface whose edges **drop away**: just outside, the scene is farther from the camera,
   or nothing is measured.
2. The step at the edge must stand out from the depth noise, which is measured in the image itself.
3. Missing depth ("shadow") at an edge is *undecided*: it can be object or background. **Color** decides, by
   comparing with the colors of this object and of its direct neighborhood.
   Color alone does not create an object, because glare and floor joints differ in color, too.
4. Surfaces that are split by shadows are joined if color and depth fit together.

## B. What makes a good grip

A grip is a pair of opposite edges of an object, with a finger on each side.

| | Rule | Best | Bad |
|---|---|---|---|
| 1 | **Hold**: the surface drops away on both sides, so that the fingers can go down | 10 mm or more | no drop |
| 2 | **Parallel**: both sides are parallel and face the fingers | exactly parallel | over 25°; from 40° the fingers slide off |
| 3 | **Width** between the fingers | 10 - 30 mm | over 50 mm; the gripper opens to 57 mm |
| 4 | **Room**: nothing in the way where the completely open fingers go down, nor on their way inwards | free | neighbor object |
| 5 | **Center of gravity**: the grip is close to it | directly above | at the end of the object |
| 6 | **Uncovered**: nothing higher lies on the object or leans against it | no edge rises | 20 % of the edges rise |

Gripper size, measured in the 3D model of the robot (`rosorin_description`): the fingertips are 9.2 mm thick (in
closing direction) and 6.6 mm wide, the largest opening is 57 mm.

Center of gravity: the object is cut into slices along its length. The mass of a slice is width x thickness.
The thickness is the drop at the edge, but at most the width of the slice, so that a background far behind the
object does not distort it.

## C. How the rules are applied

1. Every rule gives a score from 0 to 1. No rule removes a candidate. The total is the product of the scores
   (the center of gravity counts more), so one badly broken rule pulls a grip down.
2. If the center of gravity does not work, the next best position wins by itself.
3. Every grip gets a rating, and the broken rules are named:
   - **good**: no rule is badly broken
   - **doubtful**: could work, but at least one rule is badly broken or could not be checked
   - **not grippable**: physically impossible, e.g. wider than the gripper opens, or no edge to hold on to
4. If nothing stands out as an object, the best pair of edges in the image is returned, at most as "doubtful".

Anything that moves the robot later must never use a grip that is rated "not grippable".

## D. Known limits

- Uniform density is assumed. A metal shaft is heavier than it looks.
- Objects that are cut off by the image edge get a warning: their center of gravity is uncertain.
- Visible side faces can make an object look wider than it is.
- The camera has no readings at very short distance, so a tall object can appear as a hole.
- Touching objects of equal height and color can look like one object.
- An object without any depth reading of its own (very thin or very flat) is not found.
