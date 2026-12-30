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

**"The board driver does not answer"** (red box at the top of the page, `src/jetauto_panel/robot/board_watch.py`): neither the arm nor
the wheels get commands, STOP included. End the panel and start it again; services that were started by hand have to be restarted by hand.
The known cause, a lost reply of a servo that blocked the driver forever, is removed by a change in Hiwonder's
`ros_robot_controller_sdk.py` (`servo_request`, time limit 0.15 s; branch `servo-reply-timeout` in `~/ros2_ws`). An update of
Hiwonder's software can undo it, `tests/test_board_driver.py` then fails.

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

Then open `http://<robot-ip>:22222` in a browser. On the left are small, live versions of the views (RGB camera, depth camera,
2D map, 3D map), a click shows one large in the middle. The controls on the right belong to that view
([gui_rework.md](feature_definitions/gui_rework.md)).
The `.venv` holds `panel`, but not ROS, so start it from a shell where ROS 2 is sourced (see above).
Ctrl+C or the "stop App" button stops it, the chassis gets a last zero velocity command.

The camera panes show the depth camera's RGB image (`/depth_cam/rgb0/image_raw`) and a colored depth image,
streamed by the web video server of step 2 on port 8080. The colored depth image comes from `src/jetauto_panel/robot/depth_colorizer.py`
(the panel server starts it as a process of its own, it can also run alone), because the web video server would only deliver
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

"Find grips" asks `src/jetauto_panel/grip/suggestion_node.py` (started and stopped by the panel server as a process of its own) where
the objects in one image could be gripped. It **does not move the robot**. The calculation
(`src/jetauto_panel/grip/suggestion_fast.py`) takes about 0.2 s per image, in 6 worker processes of its own that the node starts,
about 0.4 s in all. The rules are in [grip_conditions.md](feature_definitions/grip_conditions.md);
`src/jetauto_panel/grip/suggestion.py` is the slower reference (1.3 s), `--ros-args -p fast:=false` makes the node use it. Let the arm
stand still while the image is taken.

The panel shows no live picture of the grips, because calculating it all the time takes computing power that the actions need.
As a demo it runs on its own, with the web video server of step 2:

```
.venv/bin/python examples/grip_suggestion_live.py
```

and then http://<robot>:8080/stream?topic=/grip_suggestion/image&type=ros_compressed

- rectangles: the two fingers seen from above, completely open, with the rank and the grip width
- green: good, yellow: doubtful, red: not grippable (still tried)
- white: outline of the object, magenta cross: estimated center of gravity

On a saved scene (`rgb.png`, `depth.png`, `camera_info.json`), this prints all grips and writes `grips.png`
(`grip/suggestion_fast.py` also prints its time and writes `grips_fast.png`):

```
cd ~/jetauto_matthias
.venv/bin/python -m jetauto_panel.grip.suggestion_fast data/example_scene
.venv/bin/python -m jetauto_panel.grip.suggestion data/example_scene
```

Tests: `cd ~/jetauto_matthias && python3 tools/run_tests.py` (with ROS 2 sourced, otherwise the tests of the gripping
are skipped; they use a simulated arm, nothing moves). About 50 s: the tests run side by side on all cores, one test may
take 30 s at most. Only some files: `python3 tools/run_tests.py mapping locate`. Shared fakes are in `tests/helpers.py`.
A test file that mostly waits for the simulated arm or chassis runs on a faster clock (`helpers.fast_clock`).

`test_grip_suggestion_fast.Speed` measures a calculation time and can fail when the computer is busy.

### Gripping

Below the grip suggestions, the panel can grip (`src/jetauto_panel/grip/grip_widget.py`). **These buttons move the arm.** Keep the area
free and the mouse on "STOP arm". The camera does not see the gripper and has no depth close to an object, so one
image is taken at the imaging position and everything after that is calculated from it.

1. "Imaging position": the arm returns to the position stored in `config/grip_config.json`. The gripper stays as it is.
2. "Find grips": takes one image and lists the objects. The picture below shows the numbers that belong to this list.
   Gray ones are out of reach: "Go above" and "Grip" drive the robot closer first.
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
For "Put into / behind" the planning runs in a process of its own (`grip/planner.py`): in the panel's process it would share
one processor core with the camera and sensor messages and take more than ten times as long.

If the gripper keeps closing beside the objects: [tools/ARM_CALIBRATION.md](tools/ARM_CALIBRATION.md) describes how to measure and correct
this with the floor and the orange ball (**moves the arm**).

### Keyboard control

The button "Keyboard control" (on both pages) opens a large camera picture; click into it to capture the mouse.
W A S D drive, the mouse turns the robot and tilts the camera (**looking down brings the gripper to the floor**, far up
looks back over the arm), Q / E turn the arm, Y / C close / open the gripper, 2 looks straight ahead, Space stops,
Esc leaves. Holding Ctrl moves the crosshair instead of the robot. A crosshair marks the middle of the picture; a right click there offers "Grip Object", "Move Here",
"Look Here", "Put down now" and "Put down here", which drives around obstacles to the spot and sets the object down
there (also in the context menu of the camera picture). **It moves robot and arm.** It stops when the browser is gone. Details and what to check:
[keyboard_control.md](feature_definitions/keyboard_control.md)

### Maps

The view "2D map" shows the map with the robot and the lidar points.

- **A 2D mapping starts with the panel and goes on in the last map** ([how](feature_definitions/map_memory.md)). The map
  and its drawings appear once the robot has found its place in it; until then drive a little, or press "New map".
  "Open" loads a saved map. For a 3D mapping press "Stop mapping" first; it starts empty, unsaved drawings are copied to
  `~/.ros/annotation_backups`.
- "2D mapping" builds the map with the lidar (slam_toolbox), "3D mapping" with camera and lidar (RTAB-Map). For 3D **the arm
  moves** to a pose that looks straight ahead and is locked there until "Stop mapping". The panel asks before.
- In the view "2D map" you can draw target poses, areas of interest, containers and objects into the map
  ([how](feature_definitions/map_annotations.md)). "Save as" writes them to `NAME.annotations.json` beside the map. A
  detector can send containers and objects on the topic `/jetauto_panel/map_objects`.
- **"Move to pose"** on an arrow drives the robot there while a mapping runs
  ([how](feature_definitions/move_to_pose.md)). The robot looks where it drives and turns to the arrow during the last
  metre. **It may back up slowly, and the lidar does not look backwards.** STOP, "Stop" beside the map, a drive joystick
  or keyboard control end it. Nav2, its relay and the map cleaner start with the mapping, their output is in `/tmp/jetauto_nav2.log`. In a 2D
  mapping, what you take away leaves the map as soon as the lidar looks through its place.
- **Search** (switch beside the map): while the robot drives, it finds objects on the floor and open containers and notes them in the map
  ([how](feature_definitions/search_mode.md)).
- **"Put into closest container"** (right click on an object) and **"Tidy area"** (right click in an area): the robot fetches one object, or all
  of the area one after the other, and puts them into the closest container ([one object](feature_definitions/put_into_closest.md),
  [an area](feature_definitions/tidy_area.md)). **It drives and moves the arm by itself**, tidying until it is stopped: "Stop" beside the map, STOP, a joystick
  or keyboard control. Stay near it: when it backs off from a container and turns, a corner can touch the container.
- "Save as" writes `NAME.pgm` and `NAME.yaml` to `~/ros2_ws/src/slam/maps`, after a 3D mapping also the database to
  `~/.ros/rtabmap_maps/NAME.db`. Existing maps are never overwritten. A map that is not saved is lost when the panel ends.
- RTAB-Map deletes its last database `~/.ros/rtabmap.db` at every start. The panel copies it to `~/.ros/rtabmap_backups` before,
  delete old copies there by hand (often around 100 MB each).
- The grip suggestions pause during a 3D mapping ("Grip" does not work then). The output of the mapping programs is in `/tmp/jetauto_mapping.log`.

- The view "3D map" shows the robot's own model at its place, with the arm and the gripper. Mouse: left = turn, right = move,
  wheel = zoom. Touch: one finger = turn, two = move and zoom. The arm is drawn where it was *sent*, not where it was
  measured: the model shows neither the way there nor a blocked servo. The wheels do not turn.
- During a 3D mapping the view "3D map" also shows its points (one per 5 cm), in the colors of the camera or by height, new
  ones every 2 s. The lidar points and the 2D map on the floor can be switched on. After the mapping its last map stays,
  without the robot: its place in the map is not known any more.
- The model is made from the vendor's files at the first start (about 10 s) and kept in `data/robot_model/` (not in git).
  It needs `xacro` and the robot type `MACHINE_TYPE` from the ROS environment (the panel is started from a shell with
  ROS sourced anyway), and Open3D in the system's Python `/usr/bin/python3` (the `.venv` has no Open3D, the panel calls the
  system's Python for it). If something is missing, the 3D view shows "No model of the robot" with the reason.

Do not use the vendor's `slam.launch.py` or `rtabmap_slam.launch.py` besides the panel: they would start the motor, camera
and lidar drivers a second time.
Plan and state: [navigation_panel.md](feature_definitions/navigation_panel.md)

### Folders

- `src/jetauto_panel/`: the package. Two rules: `panels/` never imports ROS or other parts of the package, and calculation
  (geometry, conversions, grip rules) stays free of ROS and Panel, so that it can be tested without a robot.
  - `app.py`: the panel server, puts everything together
  - `panels/`: reusable Panel components without ROS or robot logic: `joystick.py`, `camera_stream.py` (stream of a web
    video server), `camera_crosshair.py` (video pane with a crosshair, set by click or from Python).
    Each runs alone as a demo: `.venv/bin/python -m jetauto_panel.panels.joystick`
    `world_view/` is the 3D view (three.js). After a change in `world_view/js/src`: `cd` to `world_view/js`, then
    `npm ci && npm run build`. The built file `js/dist/world_view.mjs` belongs into git, the robot needs no Node.
  - `robot/`: start of the ROS 2 services, camera topics, colored depth image, lidar widget,
    `robot_model.py` makes the 3D model for the browser
  - `arm/`: geometry and smooth motion of the arm (`mover.py`), joints widget, `tilt.py` (way of the arm in the keyboard control), `looker.py` keeps the camera on an object ("Look Here")
  - `drive/`: keyboard control (`keyboard_mode.py`, `keyboard_motion.py`), chassis joysticks, `approach.py` and `approach_driver.py` drive the robot to an object ("Move Here")
  - `tracking/`: `click_target*.py` turn a click in the RGB pane into a position in robot coordinates,
    `object_tracker.py` and `object_follower.py` follow that object in the image and in the odom frame
  - `grip/`: grip suggestions and gripping, `grip_object.py` finds the grips of the clicked object and grips it ("Grip Object")
  - `navigation/`: the maps and the 3D view, `into_closest.py` ("Put into closest container"), `tidy.py` ("Tidy area")
  - `search/`: finds objects and containers in the camera image and keeps their places (`memory.py`), `lidar_box.py` places boxes with the lidar
- `tools/`: measurements on the real robot. `approach_record.py FOLDER` records a drive (commands, odometry, gyro, servos,
  camera; it only listens). `arm_trace.py` **moves the arm**.
  `floor_test.py` and `ball_calibration.py` calibrate the arm and **move it** ([how to](tools/ARM_CALIBRATION.md)).
  `tidy_sim.py` simulates tidying, nothing moves. `record_tidying.py` and `record_boxes.py` record a run, they only listen.
- `tests/`: automated tests with a simulated robot
- `recordings/`: list of the recorded runs and what came from them ([index](recordings/README.md)), the recordings are not in git
- `config/`, `data/`: stored settings, example images
- `feature_definitions/`: what is planned, in steps that can be checked by hand ([index](feature_definitions/README.md))
- `examples/`: old snippets

### Single widgets

Each widget also runs on its own, instead of the whole panel:

| Start with `.venv/bin/python -m` | Content | Port |
|---|---|---|
| `jetauto_panel.arm.joints_widget` | arm: servo sliders 1-5, grip, y / z / alpha / phi with joysticks | 22222 |
| `jetauto_panel.drive.drive_widget` | chassis joysticks, publishes `/controller/cmd_vel` | 22221 |
| `jetauto_panel.navigation.map_widget` | only the 2D map | 22221 |
| `jetauto_panel.navigation.map_demo` | demo of the 2D map, without robot | 22225 |
| `jetauto_panel.panels.world_view.world_view` | demo of the 3D view, without robot | 22223 |
| `jetauto_panel.robot.lidar_widget` | lidar scan from `/scan` | 22221 |

Do not start a standalone widget and the panel server at the same time: they use the same ports, and
two drive widgets would both publish to `/controller/cmd_vel`.
