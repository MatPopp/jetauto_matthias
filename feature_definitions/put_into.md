# Put into / behind

State: steps 0 and 1 are accepted. Steps 2 and 3 are built, not yet accepted.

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

The place comes first (the middle, else as far in as the arm reaches), then the tilt with the lowest release; 1° less tilt
counts as much as 0.5 mm lower. Needed height of the tips: rim + how far the object hangs below the tips (known
from gripping: height of the tips above the floor) + 4.5 cm (at least 2 cm). If no tilt works, the action is refused and nothing moves.

The object is turned so that its long side is parallel to the rim (the fingers close forward / back). It then stays
level when the gripper tilts, instead of one end swinging down onto the rim.
Only what is known to be at most 10 cm long (from the map, "Tidy area") is let go with the fingers side by side.

Sideways the object goes in at the click, at least 6 cm away from an end of the rim that was seen, or in the middle of a
narrow container.

### 3. Drive up in one go

If the arm reaches the container from where the robot stands, it does not drive. Otherwise it drives up without stopping:

1. Around obstacles to a place 60 cm before the rim, turning on the way so that it passes there square to the rim
   (`drive/navigate.py`, `face` and `via`). If the robot is nearer already, the place is at that distance, but at least 40 cm.
   The measured container counts as an obstacle until then, because the lidar does not see low ones.
2. **Second look** while it passes there, if the rim was more than 70 cm away when it was clicked. The camera is kept on a
   point 4 cm below the rim, so that the held object, which hangs in the lower half of the image, does not cover it.
   The robot's movement since the image was taken is taken into account.
   - Not found: the first measurement is kept, and the message says so.
   - More than 6 cm off: stop, the object is kept, the container has to be clicked again.
   - Otherwise distance, height and direction are corrected. Opening and inside height stay as in the first measurement,
     because from nearby the inside is often hidden.
3. The arm is raised to where it will be above the opening while the robot drives on. The robot does not come nearer than
   33 cm to the rim until every servo is measured to be there (30 steps at most behind its command). If one is not, the arm
   is sent there once more. If that does not help, it ends with the servo's number and the robot does not drive up. On
   2026-12-28 servo 3 ignored its commands twice, and the robot pushed the gripper into the container.
4. It stops with the rim about 22 cm ahead of its middle (6 cm before its front), or up to 2 cm nearer if the arm only gets over it from there.
   It is sent 2 cm further, since it always ends 1.5 - 2.5 cm before its goal, and the arm is planned for where it really stops.
   From the place on, the container is no obstacle for the lidar, what is in front of it still is.

While it drives to the place before the container, the robot turns towards the container at the same time and drives in any
direction (Mecanum), as "Grip Object" does. The arm rises as soon as the robot sets off if no second look is needed (rim
nearer than 70 cm when clicked) and the robot is at least 33 cm before the rim, otherwise when it passes that place.

The panel's timing line shows how long each part took.

If the rim is more than 38 cm from the robot's middle, it does not ask first whether the arm reaches it from here: it never does.

The planning calculations (where to stand, the way over the rim, whether a click is within reach) run in a process of
their own (`grip/planner.py`), so that they have a processor core to themselves. In the panel's process they share one
with the camera and sensor messages and take more than ten times as long. STOP ends the waiting for a plan.

### 4. Over the rim and back

1. After driving up, the arm is above the rim already. Without driving it goes there first.
2. Forward over the rim, then down until the fingertips are 5 cm below the rim and the object is not higher than 15 cm above the floor. If straight
   down gets neither that low nor below the rim, it only dips: shoulder, elbow and wrist by 30 steps at most, 5 - 6 cm lower in half a second.
   Limits: reach of the arm, and the clearance: 4.5 cm above the rim and 1.5 cm to the walls. If the arm does not reach that far: 3 and 1.2 cm, then 2 and 1 cm.
   If there is no such way, but the arm holds the object over the opening already (tips at least 2 cm behind the front rim and
   above it), it is lowered as far as possible and let go there. This happens at high containers: the arm is at the end of its
   reach, and the robot stops up to 2.5 cm off.
3. Open. As soon as the fingers are away from the object, up again, and the arm stays there. The robot backs off until
   the gripper is 5 cm before the front rim, at least 10 cm, because nothing else knows about the container. If it cannot
   back off (something behind): after a drive the arm stays above the container, without one it goes back the way it came.

The arm moves in one go through its waypoints and does not wait until it stands still. What it has to reach is checked
continuously: the arm at the bottom, the fingers when opening.

Gripper, camera, forearm and object are checked along every movement against the measured rim, flaps included, the
seen inside height, the far rim and the ends of the rim. The arm starts from where it is; if it would have to pass through
the container, it goes up first. If that is not possible either, the action is refused and the arm has to be raised by hand.

The object is dropped where the arm does not reach down. At a rim 24 cm high the fingers do not get below it: in the 16 cases of 2026-12-30 the
object fell from 26 - 30 cm, now from 26 cm on average.

The plan for the way over the rim is made while the robot drives the last bit. After arriving it is only checked against the rim as it
is seen from there (0.05 s), and made anew if it does not fit. All of that is calculated in the process of the planner.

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

What: over the rim, down, open, back. The robot stands in front of the container and does not drive. The text of a click also
says whether the arm reaches the container from here, after driving there, or not at all.

| Action | Expected result |
|---|---|
| Bowl, small box, tall box, with a soft object | The object is inside, the rim is not touched |
| A container that is too high | Refused with the reason, nothing moves |
| STOP while the object is still held | The arm stops, the object stays in the gripper |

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
| Driving | `drive_up()` and `straight()` in `drive/spot_driver.py` |
| Both menus, hand-over from the keyboard | the table of actions, `drive/keyboard_actions.py` |

## Limitations and assumptions

- Dark, shiny or transparent rims may give no depth readings. The action is then refused.
- A click on a raised flap: the flap counts as the rim (small box: 15 to 17 cm at its left flap, 11.5 cm beside it).
- Low containers are below the lidar (about 13 cm). The robot then relies on the measured rim and odometry.
- The size of the object along the rim is not measured. A long object can hit the side walls.
- Things beside or in front of the container are not known to the arm.
- The held object and the lowered arm hang in front of the lidar. Its points within 4.5 cm of where the arm and the object are
  calculated to be are ignored, in all actions that drive. An obstacle exactly there is not noticed. The object is assumed
  to be at most 12 cm long; a longer one can still block the drive.
- The thresholds were tested on one scene only.
- Container and robot stand on the same floor. The container does not move.
