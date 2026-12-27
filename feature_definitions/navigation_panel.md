# Navigation panel

State: in progress. Steps 1 to 4 are built. Step 1 was accepted by going on to step 2, steps 2 to 4 wait for your acceptance.

Since the rework of the GUI ([gui_rework.md](gui_rework.md)) there is no `/navigation` page any more: the maps are the
views "2D map" and "3D map" of the panel. The steps below describe them as they were built.

## Goal and use case

The vendor's examples build 2D maps (lidar) and 3D worlds (RTAB-Map), but show them only in RViz. The panel shows both in
the browser, as the views "2D map" and "3D map", with the drive joysticks and the mapping buttons beside them. The 3D view
(three.js) also shows the model of the robot at its real place, with the arm in its present pose.

## Steps

Each step works alone and is accepted before the next one.

### Step 1: 2D map

- [x] accepted

What: the map, the robot (blue, the yellow arrow points to its front) and the lidar points (red), seen from above. Without
a mapping program, the robot and the lidar points alone. When the mapping program ends, its last map stays, but the robot
is no longer shown: its place in that map is not known any more. Code: `src/jetauto_panel/navigation/`.
Tested with a simulated robot and the real `slam_toolbox`, not yet on the robot.

You check: start the panel, open `/navigation`. In a second terminal start the mapping by hand (from step 2 on this is a button):
`ros2 launch ~/ros2_ws/src/slam/launch/include/slam_base.launch.py`
- Before the mapping: robot and lidar points are there, and driving forward moves the robot towards its yellow arrow.
- With mapping: the map appears and grows, the lidar points lie on its walls, also after turning.
- Something you hold on the left of the robot shows up on the left of the arrow.
- Ctrl+C in the second terminal: the map stays, the robot disappears, the text says so.

### Step 2: Start, stop, save

- [ ] accepted

Buttons "2D mapping", "3D mapping", "Stop", "Save as ...".

- Starts only `slam/launch/include/slam_base.launch.py` or `include/rtabmap.launch.py`. The top-level files would
  start the motor, camera and lidar drivers a second time.
- One mode at a time: both publish `/map` and `map` -> `odom`.
- RTAB-Map starts with `-d`, which deletes `~/.ros/rtabmap.db`: copy it to a dated file first; no copy, no start.
- Save asks for a name and never overwrites a map (the vendor's save node always writes `map_01`). 2D maps go to
  `~/ros2_ws/src/slam/maps`, where the vendor's navigation looks for them. 3D: also the database, to `~/.ros/rtabmap_maps`,
  only after "Stop mapping" (it is complete only then).
- 3D mapping needs the arm in the `horizontal` pose (servos 1-5: 500, 750, 0, 375, 500). The panel asks before it
  moves the arm, and the arm controls are locked while 3D mapping runs.
- A 2D mapping starts with the panel, as soon as there is lidar data.
- The grip suggestion process is stopped during a 3D mapping and started again afterwards. It calculates only on request.
- A mapping program that crashes is noticed, the arm is given back and the text says so.

Code: `mapping_services.py` (start / stop), `map_files.py` (files), `mapping_widget.py` (buttons), `GripWidget.park()` (the
arm). Tested with simulated programs and arm (`tests/test_mapping.py`); 2D also with the real `slam_toolbox` and a simulated
robot, the saved map is the same as from ROS's `map_saver_cli`.

You check:
- "2D mapping", drive around, "Save as" with a name, "Stop mapping". The same name again is refused.
- "3D mapping" asks before the arm moves. Then arm sliders, joysticks and "Grip" do nothing until "Stop mapping".
- "STOP robot and arm" while the arm is on its way: it stops, and the mapping does not start.
- After stopping a 3D mapping, "Save as" writes three files. After a while the grip suggestions come back.
- "stop App" during a mapping: `pgrep -af 'rtabmap|slam_toolbox'` finds nothing.

### Step 3: Robot model in three.js

- [ ] accepted

Floor grid, robot with moving arm and gripper, mouse and touch control, buttons
"follow robot" and "view from above". Works without mapping, in the `odom` frame.

- In a tab "3D view" next to the "2D map". A hidden 3D view gets no data. Additional button "View from behind".
- The model is made once from the vendor's meshes (body 156,000 -> 15,000 triangles) into `data/robot_model/`.
- A part without a known pose is hidden, and the text says when the position of the robot is not known.

Code: `robot/robot_model.py` (model), `panels/world_view/` (three.js), `navigation/world_widget.py` (connects both). Tested
in `tests/test_world.py`, and in a browser with a simulated robot and the real `robot_state_publisher`: mouse, touch, buttons.

You check:
- Drive with the joysticks: the model moves and turns the same way as the robot.
- Move each arm slider and the gripper: the model follows in the right direction.
- Turn and zoom with the mouse and on the tablet, "View from above", "View from behind", "Follow the robot" on and off.
- Start "2D mapping": the model stays visible, now at its place in the map.

### Step 4: 3D world

- [ ] accepted

`/cloud_map` around the robot, colored by image or by height; lidar points and the 2D map as floor can be
switched on.

- New points at most every 2 s, only while the 3D view is visible. More than 150,000 are thinned evenly.
- "View from above" shows the whole map. Points close to the camera are drawn small, so that they do not hide the robot.
- After the mapping its last map stays, without the robot. With points and floor switched off the robot is back.

Code: `conversions.cloud()`, `MapSource.cloud()`, `WorldWidget`, `world_view.js`. Tested in `tests/test_world.py` and in a
browser with the real cloud of the map from 2026-12-20 (67,698 points, loaded from its database) and a simulated robot. In
that cloud the floor is level within about 3 cm over 6 x 7 m, so step 6 is probably not needed.

You check:
- "3D mapping", tab "3D view", drive around: the points appear, and the robot stands on the floor between them.
- "by height": the floor is blue, the upper parts of the walls red. Look from the side: is the floor level?
- "Lidar points" lie on the walls, "2D map on the floor" lies under the points.
- Joysticks and STOP react as fast as without the 3D view, also on the tablet.
- "Stop mapping": the map stays, the text explains why the robot is gone.

### Step 5: Look at saved maps

- [ ] accepted

without mapping: the 2D files in `slam/maps`, and the 3D database.

### Step 6: Straighten the camera (optional)

- [ ] accepted

Put the tilt into the camera's transform. This changes the vendor file
`peripherals/launch/include/aurora930.launch.py`, so it needs a separate OK, and only if step 4 shows a tilted floor.

### Step 7: Click to navigate

- [ ] accepted

Driving to a pose of the map is defined in [move_to_pose.md](move_to_pose.md).

with Nav2: goal and start pose by dragging on the 2D map, path shown in both views. Gets its own
detailed plan first, because the robot then drives by itself. Known: the joystick loop sends zero speeds 20 times per
second and must be paused, and STOP, joystick touch and a watchdog must end the drive.

## Rules for all steps

- Automated tests with simulated data before the user checks (`tests/test_map.py`, `tests/test_mapping.py`)
- Only one sender of drive commands: both pages use the same joysticks
- STOP is on this page, too

## Where the data comes from

Source: files, the saved RTAB-Map database, and the live robot earlier in the session. The robot stack was off during
the last checks, so the TF chain and rates below come from the launch files and get confirmed in step 1.

**Robot model**: `~/ros2_ws/src/simulations/rosorin_description`
- `urdf/rosorin.xacro` expands with `xacro` to 16 mesh parts, joints, axes and colors
- Meshes are binary STL in metres, which three.js can load. The wheels are part of the body, so they cannot turn.
- 213,000 triangles in all, 156,000 of them (7.8 MB) in `pro/mecanum/base_link.stl`. Tested with the installed Open3D:
  15,000 triangles / 750 kB in a few seconds, 99 % of sampled points within 2.5 mm.
- The left gripper parts and the inner and outer fingers follow `r_joint` (`mimic` entries in the URDF)
- The package has no declared license: keep the converted meshes out of git

**Poses**

| What | Source |
|---|---|
| Map -> odometry | TF `map` -> `odom`, from slam_toolbox or RTAB-Map, only while one runs |
| Odometry -> robot | TF `odom` -> `base_footprint`, from the EKF, set to 30 Hz (also topic `/odom`) |
| Robot -> every part | `/tf` and `/tf_static` from `robot_state_publisher`, already started by bringup |
| Joint angles | `/controller_manager/joint_states` -> `/joint_states` (20 Hz): `joint1`-`joint5`, `r_joint` |
| Model as text | `/robot_description` (transient local) |

**Map data**: `/map` (both modes), `/cloud_map` (RTAB-Map, 5 cm), `/scan` (10 Hz, measured). The last saved 3D map has 292 nodes
and about 64,000 points at 5 cm, so roughly 1 MB per full update.

**Limits to know**
- Joint angles are the last *commanded* ones, not measured. The model's arm jumps to the target while the real arm is
  still moving, and does not show sagging or a blocked servo.
- For the same reason the camera's TF is wrong while the arm moves: keep the arm still during 3D mapping.
- TF does not contain the camera tilt of about 3 degrees that `arm_geometry.py` (`_CAMERA_TILT`) corrects.
  At 2 m that is about 11 cm, so the 3D floor will probably look tilted. See step 6.

## Design

All parts are looked up through TF, relative to `map`, or `odom` if no mapping runs. The browser does no
kinematics: it gets one pose per part and places the meshes.

New files, in the structure of part A (`src/jetauto_panel/`):

| File | Content |
|---|---|
| `navigation/map_source.py` | ROS node: `/map`, `/cloud_map`, `/scan`, TF buffer |
| `navigation/conversions.py` | Grid -> image, cloud -> bytes, thinning. No ROS node, so it can be tested |
| `navigation/map_widget.py` | 2D map: Bokeh image, robot outline, scan |
| `navigation/world_widget.py` | Connects map source and robot model to the 3D view |
| `navigation/mapping_services.py` | Start / stop / save of the two mapping modes |
| `robot/robot_model.py` | Runs `xacro`, reads parts / colors, simplifies meshes with Open3D into `data/robot_model/` (git-ignored). Runs with the system Python: Open3D is there, not in the `.venv` |
| `panels/world_view/` | The three.js component, knows nothing about ROS |

Changed: `app.py` (second page, static folder for meshes, node added to the executor, shutdown), `README.md`, `.gitignore`.

**three.js as local source**, as in panelini's `panels/visnetwork` (own small JS project, built into one file, no CDN):

```
panels/world_view/
  world_view.py            JSComponent, _esm = Path(__file__).parent / "js/dist/world_view.mjs"
  js/package.json          three as fixed version, vite; package-lock.json
  js/vite.config.js        library build, format "es", nothing external
  js/src/world_view.js     render({ model }): scene, robot, cloud, controls
  js/dist/world_view.mjs   built file, committed
```

- `npm run build` is only needed after a change of the JS. The robot runs the committed file, without internet or Node.
- `js/node_modules/` is ignored; `js/dist/` is committed
- OrbitControls and STLLoader come from the same `three` package, so they always match
- Difference to visnetwork: `JSComponent` instead of `AnyWidgetComponent`, like the two components we already have, and
  no Vue. The small existing components (joystick, crosshair) keep their inline JS.
- First thing to try in step 3: that `param.Bytes` really arrives as binary in the browser. If not: base64 text.

Data to the browser:
- Point cloud: `param.Bytes` (float32 positions, uint8 colors), only on change, at most every 2 s; above 150,000 points
  thinned to a coarser grid
- Part poses: one float32 block (position + quaternion per part), 10 Hz, only when something moved
- Meshes: once, as static files

Reuse:
- `robot/services.py`: process start / stop pattern (own session, SIGINT, then TERM, then KILL)
- `panels/camera_crosshair.py`: pattern for a `JSComponent` with a demo of its own
- `DriveWidget.pause()` / `interrupt`, `GripWidget.stop_hooks`, watchdog of `drive/approach_driver.py`: for step 7
