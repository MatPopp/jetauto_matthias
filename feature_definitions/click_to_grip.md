# Click to grip

State: in progress. All 7 steps are built; steps 1, 2, 4, 5, 6 and 7 wait for your acceptance (restart the panel to see step 7). Step 3 was checked by you.

## Goal and use case

The RGB video pane is used for navigation. The user aims the camera (arm and drive joysticks, as now), clicks on a
thing and chooses what the robot should do with it:

- **Look Here**: the arm aims the camera at it, the robot stays where it is.
- **Move Here**: the robot drives there.
- **Grip Object**: the robot drives there, ends up at the imaging position above the object, finds a grip and grips it.
- **Put into / behind**: the held object is put into the clicked container, see [put_into.md](put_into.md).

While the robot drives, the camera keeps watching the object. The drive is controlled by the tracked object, not by a
path planned once, so the robot corrects itself while it goes. When the image loses the object, odometry fills in.

Decisions made:
- left click: crosshair; right click / long touch: context menu with "Look Here", "Move Here" and "Grip Object"
- before the click, the user aims the camera; any arm pose is possible
- the arm moves continuously into the imaging position while driving
- smooth driving; turning and translating at the same time is allowed
- stop if the lidar sees an obstacle; no driving around it

## Steps

Each step builds on the previous ones.

### Step 1: crosshair in a video pane

- [x] accepted

What (`panels/`, no robot logic):
- a new component based on `JSComponent` (like `src/jetauto_panel/panels/joystick.py`) that shows the web video server stream
- a left click / tap sets a crosshair there; Python gets the position in image pixels of the stream (not screen pixels)
- Python can set, move and remove the crosshair (position, color, label)

You check: run the demo (`.venv/bin/python -m jetauto_panel.panels.camera_crosshair /depth_cam/rgb0/image_raw`, then open
`http://<robot-ip>:22223`; or give any image URL instead of the topic).
- Click: the crosshair is exactly there and the pixel position is shown.
- Enter a position in the demo's fields: the crosshair jumps there at once.
- Resize the browser window: the crosshair stays on the same spot of the image.

### Step 2: context menu

- [x] accepted

What:
- a right click / long touch (about 0.5 s) opens a menu at that spot with the actions given from Python, for now
  "Look Here", "Move Here" and "Grip Object"
- choosing one reports action and position; Escape or a click elsewhere closes the menu without an action
- the browser's own menu does not appear
- the items are not fixed in the component: whoever uses the pane gives its own list (`actions`) and can change it at any
  time; "Look Here", "Move Here" and "Grip Object" are only what the demo and later the robot panel pass

You check: in the demo (`.venv/bin/python -m jetauto_panel.panels.camera_crosshair /depth_cam/rgb0/image_raw`, optionally followed
by your own menu item names), on the PC (mouse) and on a phone or tablet (touch).
- The menu opens at the spot.
- The chosen action and position are shown.
- Closing without a choice reports nothing.

### Step 3: the clicked spot in robot coordinates (nothing moves)

- [x] accepted

What:
- the RGB pane of the panel uses the new component
- a click shows where the spot is relative to the robot: distance, direction, height above the floor, and whether it
  comes from depth or is only a guess (the line of sight meets the floor)
- uses the servo positions at the moment of the click with `arm_geometry.camera_pose()`, and the depth at the pixel
  (median of a small window)
- the menu actions only show "not yet available"

You check: put an object at a distance you measure with a ruler (e.g. 50 cm in front, 10 cm left), aim the camera at
it in any arm pose and click it. The shown values agree within about 2 cm.

Notes: keep the arm still while clicking (a warning appears if it moved). Depth older than 1 s or missing gives a
"GUESS" (orange crosshair); depth is green. Height above the floor comes only from depth. Code: `src/jetauto_panel/tracking/click_target.py`
(geometry), `src/jetauto_panel/tracking/click_target_widget.py` (pane). First read-only check on the robot: floor points came out 8 to 29 mm
too high, so expect an offset of about 1 to 3 cm from arm inaccuracy; this is what your ruler check should measure.
Your check: fine; the floor at 2 m distance read about 50 mm too high (servo accuracy, to be improved later).

### Step 4: following the object (nothing moves by itself)

- [x] accepted

What:
- after the click the object is followed in the RGB image (template matching, at least 5 per second) and the
  crosshair moves along
- the target is kept in the `odom` frame; when the image loses it, the crosshair shows where it should be according
  to odometry, in another color
- status: "seen" or "lost, from odometry"

You check: click an object, then drive and move the arm with the joysticks.
- The crosshair stays on the object.
- Cover it with your hand: the crosshair changes color and stays roughly there.
- Take the hand away: it finds the object again.

Notes: after each click the status line under the picture says "seen (match 0.xx)" or "lost for N s, position from
odometry". Colors: seen = green (position from depth) or orange (guess); lost = blue with the label "lost". If the
place from odometry is outside the image, the crosshair disappears and the status says so. A new click follows the new
object. Code: `src/jetauto_panel/tracking/object_tracker.py` (matching, odom frame), `src/jetauto_panel/tracking/object_follower.py` (ROS inputs: image,
`/odom`, servo states topic). Read-only check on the robot (standing still): about 9 reports per second (the camera
sends 10), 3 ms per image, the crosshair did not move by a pixel. Limits: objects must lie still; plain, textureless
objects match worse; strong turning blurs the image (then odometry shows the place); the arm angles come from the servo
state topic and are a few steps off, which matters for the odometry place only.

### Step 5: the camera keeps watching the object (you drive)

- [x] accepted

What:
- the arm aims the camera at the target by itself (servo 1 turns along, servos 2-4 tilt), smoothly, while the user
  drives with the joystick
- its pose changes with the distance and is the imaging position when the target is about 20 cm in front of the robot
  (new in `arm/geometry.py`: arm pose for a wanted viewing direction)
- switched on by the menu action "Look Here" (the robot itself stays where it is; later "Move Here" and "Grip Object"
  use the same function), off by STOP or any arm joystick input

You check: click an object with the camera looking somewhere near it, choose "Look Here":
- The arm turns the camera to the object by itself, the robot does not drive.
- Now drive around the object by hand: the object stays near the image center and the arm moves without jerks.
- Drive close to it: the arm ends at the imaging position.

Notes: "Look Here" works on the spot you clicked (it also starts following it, as in step 4). The status line adds
"arm looks at the object, N cm away". It ends with "STOP arm", any arm joystick or slider input, a grip action, or when
the position of the object is unknown; the status then says why. The arm moves servos 1 to 4 only, at most 260 steps
per second. It knows how the chassis moves (the speed and turn rate from odometry) and moves the servos ahead of it,
so while the robot turns at 0.6 rad/s and drives at 0.2 m/s the camera stays on the object without lag (simulated: the
object stays within 16 pixels of the image center, mean 9; the same without this feedforward: up to 138). The servos
follow the aim like a critically damped spring with a braking curve, so a jump of the aim (a new click, the start) is
followed without overshoot (tested with a servo that lags) and starts softly; servo 5 and the gripper are untouched. Of all the poses that centre the object it
takes the one nearest to the imaging position (`arm_geometry.look_at()`), so it is exactly the imaging position when
the object lies where that looks (about 22 cm ahead); farther away the camera tilts up and rises a bit (up to about
12 cm at 1.5 m). If the object cannot be centred (behind the robot, too close) or the arm would touch the floor or the
robot, it says so and holds. Code: `src/jetauto_panel/arm/looker.py`. Checked with the real camera, odometry and servo readings
with the commands only recorded (the arm was not moved): the goal was reached in about 1 s without a step above
33 servo steps per 0.1 s.

### Step 6: "Move Here"

- [x] accepted

What:
- the robot drives by itself until the object is about 21 cm in front of the robot center, facing it: 1 cm nearer than
  where the imaging position looks (22 cm), so that the gripper can come down onto it from the imaging position. The
  arm then stands in the imaging position itself (the camera aims 1 cm behind the object), while it keeps watching
  all the way (step 5)
- speeds are calculated at least 10 times per second from the current target
- smooth: speed, acceleration and jerk limited; turning and translating at the same time allowed; slower near the goal
  and when the target is lost
- lidar: stops smoothly if something is in the way (the target itself does not count)
- STOP and any joystick input end it at once
- the drive widget pauses while it drives, otherwise both publish to `/controller/cmd_vel`
- a speed command older than 0.2 s stops the robot

You check: an object 0.5-1 m away, "Move Here".
- The robot drives there without jerks and stops with the object in the middle of the imaging view (grip pane).
- The camera never loses the object for more than 1 s.
- Put a box in the way: the robot stops and says why.
- STOP and a joystick touch stop it at once.

Driving style: it drives straight at the object from the first moment (starting at the minimum speed of 4 cm/s, the
chassis does not move below) and turns at the same time; the turn is spread so that the robot faces the object when
half of the distance is done. Notes (as built): "Move Here" in the menu; the red button "STOP robot and arm" at the top of the page, "STOP arm" of the grip
panel, a touch of a drive or arm joystick or slider, and a grip action all end it. It ends by itself when it has
arrived (the arm gets 1.5 s to settle, then the arm and drive joysticks work again), when the lidar sees something in
the way (it slows down in front of it, stops only if the body plus 1 cm would hit it, and gives up after 1 s
of standing with the place of the obstacle in the message), when the object is not seen for 3 s (10 s if it was lost in the last 30 cm, which are driven by odometry), when camera image or
odometry are older than 0.5 s, when the lidar is, or when the arm stops looking. Limits: 0.1 m/s (halved after the first trial), 0.35 m/s2, jerk
1.5 m/s3; turning 0.3 rad/s. It never drives backwards (the lidar does not see behind): if the object is already
nearer than the goal it says so. It does not start for an object further than 3 m, or without lidar. Watchdog: if the
control loop hangs for 0.25 s, zero speeds are sent. Known limits: the chassis keeps its last speed command, so if
the whole panel program dies while driving, the robot keeps going until another command arrives (press STOP /
stop the robot by hand); the lidar sees only what reaches its height (about 13 cm), no low things and nothing behind.
Code: `src/jetauto_panel/drive/approach.py` (speeds, simulated in `tests/test_approach.py`), `src/jetauto_panel/drive/approach_driver.py`. Live check
with real camera, odometry, lidar and servo readings, drive and servo commands only recorded: commands at 20 per
second, smooth ramp, final zero; the robot was not moved.

### Step 7: "Grip Object"

- [ ] accepted

What:
- like step 6; on arrival the arm settles, then "Find grips" (capture service of `grip/suggestion_node.py`)
- take the object nearest to the clicked one (at most about 3 cm away), then the existing "Grip" (`grip/grip_widget.py`)
- if there is none: stop and say why, nothing is gripped

You check:
- Click an object 0.5-1 m away and choose "Grip Object": at the end it is in the gripper and the message says so.
- Click on the bare floor: the robot drives there and reports that nothing grippable was found.

Notes (as built): menu action "Grip Object". It runs: drive there as "Move Here" (all stop rules of step 6 apply, and
if the drive ends for any reason nothing else happens) -> the arm goes to the exact imaging position and the robot has
to stand still -> "Find grips" -> the object nearest to the clicked spot is chosen, using an object image that
`grip/suggestion_node.py` now saves with every capture (`labels.png`; restart the node, an old node gives the message
"no object image") and the clicked spot projected into the image, at most 3 cm from the object -> "Grip" of the grip
panel. If nothing is within 3 cm ("Nothing found at the clicked spot: the nearest object is N cm away"), nothing is
gripped. The floor or a table (more than 30 % of the image) is not counted as an object. An object is tried whatever
its rating; if it is out of reach, the robot drives closer first (`grip_conditions.md`). The result is shown in the status
under the picture and in the grip panel. STOP buttons end every phase. Code: `src/jetauto_panel/grip/grip_object.py`; tested with the
real grip widget on a simulated arm (`tests/test_grip_object.py`): grips the clicked one of two objects, also when the
click is 2 cm beside it, drives closer if out of reach, refuses bare floor / failed drive / old node.

## Rules for all steps

- Every step gets automated tests with a simulated robot / camera (like `tests/test_grip_execution.py`) before the
  user checks it on the robot. The tests never move the real robot.
- A status line shows phase and reason. Nothing moves without a fresh, plausible position.

## Open questions and assumptions

- Objects lie on the floor and do not move.
- How far the depth is reliable (probably about 2 m): measured in step 3.
- How accurate odometry is over 1 m: measured in step 4.
- Motion blur of the camera while driving and moving the arm.
- Camera driver hangs and Wi-Fi drops happened before; what should the robot do then? (Stop.)
- "Move Here": decided: the object ends 1 cm nearer than where the imaging position looks (gripper comes from above).

## Reused

- `src/jetauto_panel/panels/joystick.py`: the `JSComponent` pattern
- `src/jetauto_panel/panels/camera_stream.py`: `robot_host()`, stream URL
- `src/jetauto_panel/arm/geometry.py`, `src/jetauto_panel/grip/grip_widget.py` (`ArmMover`, `find_grips`, `grip`)
- `src/jetauto_panel/grip/suggestion_node.py`: capture service
- `src/jetauto_panel/drive/drive_widget.py` (`DriveNode.publish_velocity`), `src/jetauto_panel/robot/lidar_widget.py` (`ScanNode`)
- `src/jetauto_panel/arm/joints_widget.py` (`pause()` / `resume()`)
