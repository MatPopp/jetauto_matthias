# Put into / behind

State: steps 0 and 1 are accepted.

## Goal and use case

The robot holds something and puts it into an open container (box, bowl, pan, organiser) or behind an edge. The
container is chosen by a click or with the crosshair of the keyboard control. The calculation is deterministic and takes
a few milliseconds; there is no learned model.

Test scene: `data/container_scene/` (five containers, camera about 34 cm above the floor, real servo positions, lidar).

## Decisions

| Question | Decision |
|---|---|
| Menu | One action "Put into / behind". With a far rim it aims for the opening, without one just behind the edge |
| Position | Middle of the opening, or as far in as the arm reaches |
| Release | As low as arm, rim and the measured inside height allow |
| Second look | Yes, shortly before the container; the held object may hide part of the view |

## Strategy

### 1. Find the rim

The click may land anywhere on the container: front, rim, opening or far wall. The rim may lie above or below it.
Every depth reading becomes a point in the robot's frame: distance along the floor and height above it.

1. The whole image column through the click, above and below it, is cut into segments wherever two neighbouring points
   are more than 40 mm apart. Height counts, too: close to the robot the distance hardly changes at a low rim.
2. The clicked segment is the **inside** of the container if the segment below it ends at about the same height
   (45 mm) and at most 45 cm nearer. That lower segment is then the front. Otherwise the clicked segment is the front.
3. The top of the front is the **front rim**. The top of the inside is the **far rim**, its lowest point the inside
   height. Without an inside there is only an edge ("behind").
4. **The front rim is roughly horizontal.** The same is done for 17 columns up to 12 cm to both sides, and the height
   most of them agree on (12 mm) wins. This removes notches, corners and most flaps. A click
   on the floor beside a container does not count for it.

The direction into the container is at right angles to the line through the rim points, the opening is measured along it.
The inside height is the lowest point that is *seen*; the bottom may be hidden and lower.

For the clearance, the highest point over the width of object and gripper counts, not the common height.

Refused: no jump is found, or the rim is lower than 25 mm. A click on the floor in front of a container picks that
container; the rim that was found is marked in the picture.

Tested on the test scene with 400 random clicks per container. Right = within 25 mm of the height read from the image:

| Container | Rim height | Opening front to back | Right, one column | Right, horizontal rule |
|---|---|---|---|---|
| Tall box | 21 cm | 25 cm | 100 % | 100 % |
| Organiser | 21 to 22 cm | 28 cm | 90 % | 100 % (1 click wrong) |
| Small box | 11.5 cm | 16 cm | 94 % | 98 % (the rest: on its raised flap) |
| Bowl | 6.5 cm | 13 cm | 100 % | 100 % |
| Pan | 6 cm | 20 cm | 100 % | 100 % |

About 15 ms per click.

### 2. Check the reach before driving

The front of the robot is 16 cm ahead of its centre, so the rim is at least 17.5 cm away. The gripper has to tilt
forward for high rims. Highest fingertip position above the floor:

| Tilt | tips 22.5 cm ahead | 25 cm | 30 cm |
|---|---|---|---|
| 15° | 16 cm | 12 cm | - |
| 30° | 21 cm | 19 cm | 9 cm |
| 45° | 26 cm | 24 cm | 20 cm |
| 60° | 30 cm | 29 cm | 26 cm |

The smallest tilt that works is used. Needed height of the tips: rim + how far the object hangs below the tips (known
from gripping: height of the tips above the floor) + 2 cm. If no tilt works, the action is refused and nothing moves.

The object is turned so that its long side is parallel to the rim (the fingers close forward / back). It then stays
level when the gripper tilts, instead of one end swinging down onto the rim.

### 3. Drive, second look, drive up

1. Drive around obstacles until the rim is 50 cm from the robot's centre, facing it (`drive/navigate.py`).
2. **Second look.** The camera is tilted so that the rim is in the upper third of the image. The held object hangs in the
   middle of the lower half, 9 to 25 cm from the camera, and does not cover it there.
   - The rim is searched only within 6 cm of where the first measurement expects it, not from the click upwards.
   - Readings nearer than the held object can reach are ignored.
   - Three strips (left, middle, right) are used; hidden ones are left out.
   - Not found: the first measurement is kept, and the message says so. More than 6 cm off: stop, the object is kept.
3. Drive straight up to the rim, slowly, until the front is 1.5 cm before its nearest point. The container is no
   obstacle for the lidar here, everything beside it still is.

### 4. Over the rim and back

1. Lift to the needed height in front of the robot, while it stands at 50 cm.
2. After driving up: forward over the rim, then down as low as possible. Limits: 1 cm above the inside height,
   gripper and arm 1 cm away from the rim, reach of the arm.
3. Open, and return the same way: up, back over the rim. Then the robot backs off 10 cm, so that the arm is free.

The object is dropped where the arm does not reach down: about 20 cm in the tall box, nearly nothing in bowl and pan.

STOP, a drive key, a click and a touched joystick end the action, as for "Put down here". The object stays in the gripper
unless it was opened already.

## Steps

### Step 0: Join repeated code

- [x] accepted

What: code that this action would otherwise copy again gets one place. Behaviour stays the same, except that "Put down
at angle" no longer says how far to drive if the place is out of reach.

| Repeated | Becomes |
|---|---|
| Pixel and depth to a point, and back | `unproject`, `project`, `camera_to_base` in `arm/geometry.py` |
| Sequence of "Put down here" | base class `PutAction` in `grip/action.py` |
| Loops of the spot driver | one loop, `drive()` and `straight()` in `drive/spot_driver.py` |
| Free arm movement, lidar points on the robot itself | one function each in `grip/plan.py`, `drive/approach.py` |
| Lists of menu actions in three files | `tracking/menu.py` for both menus |

| Action | Expected result |
|---|---|
| Grip Object, Move Here, Put down here, in both menus | As before |

### Step 1: Find the rim (calculation only)

- [x] accepted

What: `grip/container.py`, without ROS. A click in the camera picture shows rim height, distance and opening in the
text below it and marks the front rim with a pink line, until the robot moves. Nothing moves by the click. Whether the arm
reaches it is added in step 2.

| Action | Expected result |
|---|---|
| Click on the front of each container | Rim height and opening agree with a ruler within 1.5 cm |
| Click into a container | The same values as for its front |
| Click on the floor in front of a container | That container |
| Click on the floor without a container behind it | "No rim" |
| Click on a closed box or another thing higher than 25 mm | "Edge" with its height, without an opening |

### Step 2: Put into, standing in front

- [ ] accepted

What: over the rim, down, open, back. The robot is placed in front of the container by hand and does not drive.

| Action | Expected result |
|---|---|
| Bowl, small box, tall box, with a soft object | The object is inside, the rim is not touched |
| A container that is too high | Refused, nothing moves |

### Step 3: Drive there with the second look

- [ ] accepted

What: the whole action in both menus (camera picture and keyboard control).

| Action | Expected result |
|---|---|
| Container 1 m away, straight ahead and at an angle | The object is inside, the container has not moved |
| A long object that hides part of the view | The same, or the message that the first measurement was used |
| STOP or a drive key on the way | The robot stops, the object is still held |

## Reused

| Part | From |
|---|---|
| Spot, points in the robot's frame | `tracking/click_target.py`, `arm/geometry.py` |
| Tilted gripper, free way | `grip/plan.py` (`_find_path`, `safe_way`), with the rim as an additional obstacle |
| Sequence, STOP, reporting | `PutAction` in `grip/action.py`, shared with "Put down here" |
| Driving | `drive()` and `straight()` in `drive/spot_driver.py` |
| Both menus, hand-over from the keyboard | the table of actions, `drive/keyboard_actions.py` |

## Limitations and assumptions

- Dark, shiny or transparent rims may give no depth readings. The action is then refused.
- A click on a raised flap: the flap counts as the rim (small box: 15 to 17 cm at its left flap, 11.5 cm beside it).
- Low containers are below the lidar (about 13 cm). The robot then relies on the measured rim and odometry.
- The thresholds were tested on one scene only.
- Container and robot stand on the same floor. The container does not move.
