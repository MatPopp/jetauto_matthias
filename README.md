# jetauto_matthias
scripts and programs for use with a hiwonder ROS Orin Pro (previously jetauto-pro) robot

# Installation

Once, and again after a new `.venv` (it only links this folder, changes of the code need no new installation):

```
cd ~/jetauto_matthias
.venv/bin/pip install -e . --no-deps
```

# Startup

The panel and the single widgets (joints / drive / lidar) check at start,
whether the ROS 2 services they need are running (`src/jetauto_panel/robot/services.py`). Missing ones are started,
with their output in `/tmp/jetauto_bringup.log` and `/tmp/jetauto_kinematics.log`, and stopped again when the script ends.
Services that were started by hand are never touched; the stack of `start_app_node.service` (boot) is stopped first. So steps 2 and 3 are only needed to run the stack by hand.

Run each step in its own terminal (zsh, so that `~/.zshrc` sources ROS 2 Humble and `~/ros2_ws`).
Start them in this order, every step needs the previous one.

## 1. Stop the automatic start

The robot starts its own app stack at boot (`start_app_node.service`, which runs `ros2 launch bringup bringup.launch.py`).
They stop it themselves (`sudo -n systemctl stop start_app_node.service`, works because `ubuntu` has
passwordless sudo) and start their own stack. Only if you start the stack by hand, stop it first:

```
sudo systemctl stop start_app_node.service
```

## 2. Start ROS 2 services

```
ros2 launch bringup bringup.launch.py
```

This starts, among others, the servo / chassis controller, the depth camera, the lidar, the gamepad control, `rosbridge` (port 9090),
the `web_video_server` (port 8080, used for the camera images in the panel) and the arm's initial pose.

## 3. Start the kinematics service

```
ros2 launch kinematics kinematics_node.launch.py
```

Needed for the y / z / alpha / phi sliders of the joints widget (inverse and forward kinematics).
Start it after step 2: it waits for `/controller_manager/init_finish`.

## 4. Start the control panel

```
cd ~/jetauto_matthias
.venv/bin/python -m jetauto_panel
```

(`scripts/jetauto_panel_server.py` does the same, for the old way to start it.)

Then open `http://<robot-ip>:22222` in a browser.
The `.venv` holds `panel`, but not ROS, so start it from a shell where ROS 2 is sourced (see above).
Ctrl+C or the "stop App" button stops it, the chassis gets a last zero velocity command.

The camera panes show the depth camera's RGB image (`/depth_cam/rgb0/image_raw`) and a colored depth image,
streamed by the web video server of step 2 on port 8080. The colored depth image comes from `src/jetauto_panel/robot/depth_colorizer.py`
(a node that the panel server starts itself, it can also run alone), because the web video server would only deliver
the raw 16 bit depth as an almost black 8 bit image. The node makes the JPEGs itself and the web video server
forwards them unchanged (`type=ros_compressed`), which keeps the delay low (about 75 ms for a frame in the browser's
direction, instead of 600 ms when the server converts the raw image).

Colors: a rainbow (red - yellow - green - cyan - blue - magenta - red) that repeats every 256 mm, so about 6 color
steps per millimetre, and fades to 50 % brightness at 4 m. Black means no depth reading. Parameters of the node
(`ros2 run`-style `--ros-args -p cycle_mm:=128`): `cycle_mm`, `far_mm`, `far_brightness`, `jpeg_quality`.
The browser load is about 0.6 MB/s for this pane.
The panes load the images from the robot's own address (detected automatically). If the images stay empty, because
you opened the panel through another interface than the default network, set it by hand:
`JETAUTO_HOST=<address> .venv/bin/python -m jetauto_panel`.

### Grip suggestions

The third camera pane shows where objects could be gripped (`src/jetauto_panel/grip/suggestion_node.py`, started and stopped by the
panel server as a process of its own). The picture itself only looks at the images and **does not move the robot**.
The calculation (`src/jetauto_panel/grip/suggestion_fast.py`) takes about 0.2 s per image, in 6 worker processes of its own that
the node starts. "Find grips" takes an image of its own, about 0.4 s in all. The rules are in
[grip_conditions.md](feature_definitions/grip_conditions.md); `src/jetauto_panel/grip/suggestion.py` is the slower reference
(1.3 s), `--ros-args -p fast:=false` makes the node use it. Let the arm stand still while the image is taken.

- rectangles: the two fingers seen from above, completely open, with the rank and the grip width
- green: good, yellow: doubtful, red: not grippable
- white: outline of the object, magenta cross: estimated center of gravity

On a saved scene (`rgb.png`, `depth.png`, `camera_info.json`), this prints all grips and writes `grips.png`
(`grip/suggestion_fast.py` also prints its time and writes `grips_fast.png`):

```
cd ~/jetauto_matthias
.venv/bin/python -m jetauto_panel.grip.suggestion_fast data/example_scene
.venv/bin/python -m jetauto_panel.grip.suggestion data/example_scene
```

Tests: `cd ~/jetauto_matthias && .venv/bin/python -m unittest discover tests` (with ROS 2 sourced, otherwise the tests of
the gripping are skipped; they use a simulated arm, nothing moves)

### Gripping

Below the grip suggestions, the panel can grip (`src/jetauto_panel/grip/grip_widget.py`). **These buttons move the arm.** Keep the area
free and the mouse on "STOP arm". The camera does not see the gripper and has no depth close to an object, so one
image is taken at the imaging position and everything after that is calculated from it.

1. "Imaging position": the arm returns to the position stored in `config/grip_config.json`. The gripper stays as it is.
2. "Find grips": takes one image and lists the objects. The picture below shows the numbers that belong to this list
   (not the numbers of the live picture above). Gray ones are out of reach, the list says how far to drive.
3. "Go above": the completely open gripper stops about 5 cm above the object. Nothing is gripped yet.
   If it is not centered, correct with "forward", "back", "left", "right", "up", "down" (2 mm each, seen from the robot).
   The correction is saved and used for all later grips.
4. "Grip": opens completely, goes down, closes, lifts and reports whether something is between the fingers.
   The arm moves in one smooth motion from where it is, past the position above the object, down to the object, with
   limited acceleration and a slow last part (`src/jetauto_panel/arm/profile.py`), because the shoulder servo stalls when it is
   braked hard at low height. The gripper opens while the arm stands still ("Find grips" already does it during the
   image). The timing line under the status shows where the time went. `tools/arm_trace.py` measures on the real arm
   how well the servos follow a move (**moves the arm**).
   The fingertips swing about 2 cm forward while closing, so they only reach their final depth when closed.
5. "Put down": puts the object back at the same place, seen from the robot, and opens completely.
   With a value in "Put down at angle", the gripper is turned before going down, to put objects down in one direction.
   The angle is the direction in which the fingers close, seen from above: 0° = forward / back, 90° = left / right,
   counted towards the left. "Grip" shows the angle it gripped at. Leave the field empty to put it down as gripped.
   Only the place where the object was is known to be free, not the area around it.

Do not drive between the image and the grip (the panel then asks for a new image), and do not move the objects.
The arm goes down in one motion. If it then is not
where it should be because something blocks it, it goes back up. "STOP arm" leaves the arm where it is, it does not switch
the servos off. Sliders and joysticks of the arm are ignored while one of these buttons works.

The calculation is in `src/jetauto_panel/grip/plan.py` (way of the gripper) and `src/jetauto_panel/arm/geometry.py` (arm, camera and
gripper, from the URDF). Not considered: other objects beside the way of the gripper, except that it passes above the
highest one.

### Folders

- `src/jetauto_panel/`: the package
  - `app.py`: the panel server, puts everything together
  - `panels/`: reusable Panel components without ROS or robot logic: `joystick.py`, `camera_stream.py` (stream of a web
    video server), `camera_crosshair.py` (video pane with a crosshair, set by click or from Python).
    Each runs alone as a demo: `.venv/bin/python -m jetauto_panel.panels.joystick`
  - `robot/`: start of the ROS 2 services, camera topics, colored depth image, lidar widget
  - `arm/`: geometry and smooth motion of the arm (`mover.py`), joints widget, `looker.py` keeps the camera on an object ("Look Here")
  - `drive/`: chassis joysticks, `approach.py` and `approach_driver.py` drive the robot to an object ("Move Here")
  - `tracking/`: `click_target*.py` turn a click in the RGB pane into a position in robot coordinates,
    `object_tracker.py` and `object_follower.py` follow that object in the image and in the odom frame
  - `grip/`: grip suggestions and gripping, `grip_object.py` finds the grips of the clicked object and grips it ("Grip Object")
- `tools/`: measurements on the real robot. `approach_record.py FOLDER` records a drive (commands, odometry, gyro, servos,
  camera; it only listens). `arm_trace.py` **moves the arm**.
- `tests/`: automated tests with a simulated robot
- `config/`, `data/`: stored settings, example images
- `feature_definitions/`: what is planned, in steps that can be checked by hand ([index](feature_definitions/README.md))
- `examples/`: old snippets

### Single widgets

Each widget also runs on its own, instead of the whole panel:

| Start with `.venv/bin/python -m` | Content | Port |
|---|---|---|
| `jetauto_panel.arm.joints_widget` | arm: servo sliders 1-5, grip, y / z / alpha / phi with joysticks | 22222 |
| `jetauto_panel.drive.drive_widget` | chassis joysticks, publishes `/controller/cmd_vel` | 22221 |
| `jetauto_panel.robot.lidar_widget` | lidar scan from `/scan` | 22221 |

Do not start a standalone widget and the panel server at the same time: they use the same ports, and
two drive widgets would both publish to `/controller/cmd_vel`.
