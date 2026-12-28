# Keyboard control mode

State: steps 1 to 7 are accepted on the robot.

## Purpose

The keyboard control mode operates the chassis, the camera direction, the arm and the gripper with keyboard and mouse,
in the manner of a first person shooter. It is switched on by a button and shows an indicator while it is active.

## Requirements

- W / A / S / D move the chassis, horizontal mouse movement turns it.
- Vertical mouse movement tilts the camera over the whole range the arm allows: down to the floor, up, and further over
  the arm to the back (upside down).
- Looking down far enough brings the gripper to the floor, so that objects can be gripped manually.
- Q / E turn the arm (servo 1) left / right. 2 returns the view to the center.
- Y closes and C opens the gripper at constant speed.
- While Ctrl is held, the mouse moves the crosshair instead of the robot, without lag, to aim an action.
- Velocity changes are smooth: the chassis accelerates from standstill to maximum speed in 1 s and stops in 0.5 s.
- W, A, S and D act by the share of the last 0.5 s they were held (averaged in the browser). Tapping a key repeatedly
  gives a steady, lower speed. A held key reaches its full share after 0.5 s.

## Operation

The button "Keyboard control" is above the camera picture of the view "RGB camera". In the panel it takes the middle of the page (the strip and the side bar stay visible), elsewhere the whole window. It opens a large
camera picture. A click into the picture captures the mouse (browser "pointer lock") and activates the mode. An
indicator shows ACTIVE, the camera tilt, the gripper opening and the held keys. Esc ends the mode.

| Input | Effect |
|---|---|
| W / S | drive forward / backward |
| A / D | drive sideways left / right (Mecanum wheels) |
| Mouse left / right | turn the chassis by an angle proportional to the mouse movement |
| Mouse up / down | tilt the camera: from the gripper on the floor to looking back over the arm |
| Q / E | turn arm and camera left / right (servo 1) |
| Y / C | close / open the gripper while held (1.5 s from open to closed) |
| 2 | center the view: straight ahead and level, gripper unchanged |
| Ctrl (held) | the mouse moves the crosshair, the robot stands, see below |
| Space | stop all motion |
| Esc | end the mode |

- W, A, S, D, Q, E and 2 are identified by their position on the keyboard.
- Y and C are identified by their letter (on a German keyboard, Y is at the position of the English Z).
- A slider sets the mouse sensitivity.

## Motion

The ramps are calculated on the robot, so that network delays do not affect the smoothness.

| Quantity | Maximum | Ramp |
|---|---|---|
| Driving | 0.27 m/s | 1 s to maximum, 0.5 s to standstill |
| Turning (chassis) | 1.0 rad/s | same, but it starts and ends at 0.28 rad/s: slower does not turn the wheels |
| Servo 1 | 60°/s | same |
| Camera tilt | 45°/s | same |
| Gripper | 300 servo steps/s | none (constant speed) |

A change of direction brakes first and then accelerates. Diagonal driving is not faster than straight driving.

## Arm movement (`arm/tilt.py`)

Vertical mouse movement moves the arm along one fixed path. Servos 2, 3 and 4 are interpolated between four poses, so
that moving up and down follows the same path without drift.

| Camera tilt | Arm pose |
|---|---|
| 194° (backwards and slightly down, picture upside down) | over the back, camera 7 cm above screen and lidar |
| 90° (straight up) | upright |
| 0° (straight ahead) | upright, lowest load on servo 2 |
| -87° (straight down) | open fingertips 2 mm above the floor, 20 cm in front of the robot center |

- While the fingers close at the floor, the arm compensates the change of the tip position (up to 25 mm), so that the
  tips stay at floor level.
- The floor height includes the correction of the grip settings (`config/grip_config.json`).
- Activating the mode moves nothing. From a pose beside the path (for example the imaging position), the arm joins the
  path within the first 45° of mouse movement.

### Protection of servos 2 and 10

- The floor cannot be reached without servo 2: below 0° it moves forward and carries the weight of the arm.
- Servo 2 is commanded at most 60 steps ahead of its measured position. If it stays behind without moving, downward
  motion stops and the indicator shows "SERVO 2 DOES NOT FOLLOW: look up".
- The gripper (servo 10) is commanded at most 90 steps beyond the position at which an object stops the fingers.

## Crosshair and action menu

A small crosshair marks the centre of the picture. A right click opens a menu with actions on the spot under the
crosshair. The chassis and arm stop, and the pointer is released for the choice. A choice, another right click or a
click beside the menu captures the pointer again. Esc leaves the keyboard mode.

| Entry | Action |
|---|---|
| Grip Object | As in the context menu of the camera picture: drive to the object and grip it |
| Move Here | Drive to the spot |
| Look Here | The arm keeps the camera on the object |
| Put down now | As the "Put down" button: the object is set down at the same place relative to the robot where it was gripped |
| Put down here | Drive to the spot and set the object down there, see below. Greyed out while nothing is held |
| Put into / behind | Put the object into the container or behind the edge under the crosshair, see [put_into.md](put_into.md) |

### Aiming with Ctrl

The servos follow the mouse with a delay, which makes it hard to bring a small object exactly into the centre.

- While Ctrl is held, mouse movement moves neither chassis nor arm. It moves the crosshair over the picture, without
  delay. The crosshair starts where it is (the centre) and follows the movement; it does not jump to a mouse position.
  It stays inside the picture.
- Drive, arm and gripper keys have no effect meanwhile, and keys held when Ctrl is pressed are released: the robot
  stands. A movement that is still under way is finished.
- A right click opens the menu at the crosshair; the action is executed at that spot. "Put down now" has no spot.
- Releasing Ctrl returns the crosshair to the centre. With the menu open it stays on the spot until the menu closes.
- Ctrl+W closes a browser tab and cannot be suppressed by a page. While the keyboard control is on, the browser asks
  before it closes or reloads the page.

### Hand-over

For Grip Object, Move Here, Put down now and Put down here, the action takes over the robot. The overlay stays open and shows the
progress. Keyboard control returns when the action has ended, successfully or not; the result is shown for a few
seconds. Keys held at that moment count only after a new press.

| While an action runs | Effect |
|---|---|
| W, A, S, D, Q, E, Space or a mouse click | The action stops, keyboard control returns |
| Mouse movement, other keys | Ignored |
| Esc, window or tab change, no report from the browser for 2 s | The action stops, the keyboard mode ends |
| STOP | The action stops, the keyboard mode ends |
| A touched joystick (while driving) | The action stops, the keyboard mode ends |

### Look Here

Look Here does not take over: the chassis stays under keyboard control (W, A, S, D, mouse left / right) while the arm
keeps the camera on the object. Input for the arm ends Look Here and returns the arm to the keyboard: Q, E, 2, Y, C,
Space, or a clear vertical mouse movement (more than 60 pixels). If the keyboard mode ends, the arm goes on looking;
STOP ends it.

## Put down here

Sets the held object down at a spot on the floor. Available in the keyboard menu (spot under the crosshair) and in the
context menu of the camera picture (clicked spot).

1. The spot is measured once. A spot more than 35 mm above the floor (by the depth camera), more than 3 m away or not
   on the floor at all is refused. Its place is then kept by odometry; the camera does not follow it.
2. If the arm reaches the spot from where the robot stands, the object is set down at once.
3. Otherwise the robot drives until the spot is within reach, facing it, while the arm keeps the camera on the spot, as
   for "Move Here" and "Grip Object". Arm and chassis move at the same time. Only if the direct arm movement would touch
   something (low arm), the arm is lifted to the imaging position first. Then the object is set down.

The object is turned relative to the robot as it was when gripped, or as "Put down at angle" says. The fingertips end at
the same height above the floor as at gripping.

### Driving around obstacles (`drive/navigate.py`)

- A path is searched on a 5 cm grid around the lidar points, twice a second. It keeps the robot's middle 23 cm from
  them, or 16 cm if there is no way otherwise (a gap of about 33 cm). It stops, or does not turn, only if the body
  plus 1 cm would hit something.
- Points are remembered for 4 s. The robot turns to where it goes and drives forwards, at most 0.15 m/s.
- It gives up, keeping the object, if there is no free way for 3 s, if it gets no nearer for 15 s, if something stands
  at the spot, or without current lidar or odometry data. The reason is shown.
- The planner takes obstacle points from any source; cells of a map can be added later.

## Safety

- The chassis keeps its last speed until a new command arrives. Motion therefore requires a continuously renewed
  command: the browser reports the held keys 20 times per second. Without a report for 0.3 s, robot and arm stop
  (lost Wi-Fi, closed laptop, crashed or frozen browser). After 2 s the mode ends.
- The reports have a line of their own (`drive/keyboard_socket.py`), and the browser sends the next one only after the answer to
  the last. On a busy robot there are fewer of them, but none is old. Before, up to a minute of them waited on 2026-12-28, and
  the robot went on moving after the keys were released.
- After such a stop, a key that is still held has no effect until it is pressed again.
- A watchdog on the robot stops the chassis if the control loop stalls for 0.25 s. It goes on when the loop is back, with the
  speed starting from zero; after 2 s the keyboard control ends.
- Further stop conditions: Space, Esc, loss of mouse capture, window or tab in the background, closed page, STOP,
  operation of a joystick or slider.
- Only one browser page controls the robot at a time.
- The mode does not start while the robot drives autonomously ("Move Here") or a grip action is running. Starting it
  ends "Look Here". A grip action or a menu action of the camera picture ends the mode.
- While the arm is locked (3D mapping), only driving and turning are available.

### Limitations

- If the panel process itself dies, no zero speed is sent. This also applies to the joysticks and "Move Here".
- There is no obstacle stop while driving by keyboard, as with the joysticks.
- "Put down here" sees obstacles with the lidar only: not things below its plane (about 13 cm) or table tops.
- "Put down here" relies on odometry: the error grows with the distance driven and the amount of turning.
- With the gripper at the floor, driving drags it along.
- In the upside-down view, left and right of the mouse appear mirrored.
- The mode requires a PC with keyboard and mouse.

## Implementation

| File | Content |
|---|---|
| `panels/keyboard_control/` | browser part (keys, mouse), independent of ROS |
| `drive/keyboard_motion.py` | speed ramps (calculation only) |
| `arm/tilt.py` | arm path (calculation only) |
| `drive/keyboard_mode.py` | control loop |
| `drive/keyboard_widget.py` | button of a page |
| `tests/test_keyboard.py` | automated tests with a simulated robot |
| `drive/keyboard_actions.py` | the actions of the right-click menu |
| `drive/navigate.py`, `drive/spot_driver.py` | path around obstacles to a spot; the loop that drives it |
| `drive/takeover.py` | joysticks, watchdog and final stop, shared with "Move Here" |
| `grip/put_here.py`, `grip/action.py` | "Put down here"; what carrying and gripping actions share |
| `tracking/menu.py` | the names of the actions, for both menus |
| `tests/test_keyboard_actions.py` | the actions of the menu with stand-ins |

## Verification steps

Each step is accepted separately after verification on the robot, with free space around it.

### Step 1: Mode, camera picture, driving

- [x] accepted

| Action | Expected result |
|---|---|
| W, A, S, D and combinations | motion in the four directions and diagonally; about 1 s to full speed, stop in about 0.5 s; tapping W repeatedly drives slowly and steadily |
| While driving: Esc, switching the window, closing the tab, disconnecting the PC's Wi-Fi | the robot stops in each case |
| Operating a joystick, or STOP from a second device | the mode ends |

### Step 2: Turning with the mouse

- [x] accepted

| Action | Expected result |
|---|---|
| Mouse right / left | the robot turns right / left |
| Small mouse movement | small turn; turning ends shortly after the mouse stops |

### Step 3: Camera tilt

- [x] accepted

| Action | Expected result |
|---|---|
| Mouse down | the gripper reaches the floor without hovering or pressing; otherwise the floor height needs adjustment |
| Mouse up from the floor | the arm lifts again; no "SERVO 2 DOES NOT FOLLOW" on the way |
| Mouse far up | the camera passes the vertical and looks back; screen, lidar and cables are not touched |

### Step 4: Arm rotation, centering, gripper

- [x] accepted

| Action | Expected result |
|---|---|
| Q / E | the arm turns left / right |
| 2 | the camera looks straight ahead and level |
| At a small object: look down, hold Y, look up | the object is gripped and held |
| C | the object is released |

### Step 5: Crosshair and action menu

- [x] accepted

| Action | Expected result |
|---|---|
| Open the keyboard mode | A small crosshair marks the centre of the picture |
| Right click | The robot stops, the pointer is released, the menu opens. A choice or a click beside the menu captures the pointer again |
| Centre an object, choose "Grip Object" | The robot drives there and grips it, then keyboard control returns; the object is held |
| "Put down now" | The object is set down, then keyboard control returns |
| Choose "Move Here", press W while it drives | The drive stops and keyboard control returns; the robot drives only after a new key press |
| Choose "Grip Object" with nothing in the centre | Keyboard control returns and the reason is shown |
| Choose "Look Here", drive and turn | The arm keeps the camera on the object until it gets input of its own |

### Step 6: "Put down here"

- [x] accepted

Test with free floor around the robot and a low-risk object.

| Action | Expected result |
|---|---|
| Right click with an empty gripper | "Put down here" is greyed out |
| Grip an object, look at a spot within reach, choose "Put down here" | The object is set down at the spot without driving |
| Look at a spot about 1 m away, choose "Put down here" | The robot drives there with the camera on the spot, arm and chassis moving together, and sets it down within a few centimetres of the spot |
| Put a box between robot and spot | The robot drives around it without touching |
| Choose a spot on top of the box | Refused, the object stays in the gripper |
| Press a drive key while it drives | The robot stops, the object stays held, keyboard control returns |
| Choose "Put down here" in the context menu of the camera picture | Same behaviour for the clicked spot |

### Step 7: Aiming with Ctrl

- [x] accepted

| Action | Expected result |
|---|---|
| Hold Ctrl, move the mouse | The crosshair moves with the mouse without lag, robot and arm do not move |
| Release Ctrl | The crosshair is in the centre again, the mouse moves the robot |
| Hold Ctrl, put the crosshair on an object beside the centre, right click, "Grip Object" | The robot grips that object |
| The same with "Move Here" or "Put down here" | The action uses the spot under the crosshair |
| Press W while Ctrl is held | Nothing moves |

## Assumptions

- "Center" (key 2) means straight ahead and level, not all servos at their middle position. The gripper is unchanged.
- Vertical mouse movement is not inverted: mouse up looks up.
