# Move to pose

"Move to pose" on an arrow of the 2D map ([map_annotations.md](map_annotations.md)) drives the robot there. The robot
ends at the arrow's place, facing its direction.

## Behaviour

- Available while a mapping runs (2D or 3D). Nav2 and the relay start and stop with the mapping.
- Final step: from 30 cm before the pose, if the straight way is free, the panel drives straight onto it (at most
  0.1 m/s) and ends within 3 cm and 6°. It also takes over from 60 cm (forwards or sideways) if Nav2 gives up or does
  not come nearer for 5 s. It uses only the lidar, not the costmaps.
- The robot looks where it drives and turns to the arrow's direction during the last metre of straight distance.
- Backwards driving is possible at up to 8 cm/s, for arrows that point back against the way of arrival. The lidar does
  not look backwards: there only the map and what the costmaps remember protect. Something new behind the robot is hit.
- The goal is sent and the arm starts to the travel pose (camera looks ahead; "Put into closest container"
  gives one of its own for the way to the container) at the same moment. Until the arm is there
  the speed is limited to 0.1 m/s. With a held object the arm moves only if the way is free, else it stays. In a 3D
  mapping the arm is in that pose already.
- The arm is reserved for the whole drive: grip actions are refused.
- Another arrow may be chosen while driving.
- The map shows the planned path, and a line of text the distance left.
- In a 2D mapping, what the lidar looks through leaves the map within about a second (map, Nav2 and saved map), and so
  does whatever the map has under the robot. Where the lidar does not look (behind, farther than 4 m, no return), the map
  stays as it is. A 3D map is not cleaned: it also has what the camera saw below the lidar.
- Refused: no mapping, a pose not drawn into a map, no lidar data, Nav2 not ready, another drive or grip action running.
- The drive ends on: arrival, STOP, "Stop" beside the map, keyboard driving, a touch of a drive joystick, the end of the
  mapping, loss of lidar data, the end of Nav2 or the relay, no way found. A closed browser does not end it.

## Parts

| Part | Task |
|---|---|
| `config/nav2/`, `launch/nav2.launch.py` | Nav2: planner and MPPI controller for the mecanum chassis |
| `navigation/nav_relay.py` | own process, the only one that sends Nav2's speeds to the wheels; lidar without the arm |
| `navigation/map_cleaner.py` | own process: `/map` without what the lidar looks through, as `/map_nav`. With low things to avoid as `/map_drive`, for Nav2 |
| `navigation/nav_services.py` | starts and stops Nav2, the relay and the map cleaner |
| `navigation/nav_client.py` | goal, planned path and heartbeat (ROS) |
| `navigation/final_step.py` | the straight drive onto the pose (no ROS) |
| `navigation/nav_driver.py` | refusals, arm, speed limit, every way to end |
| `navigation/route_drawing.py` | path and text on the page |
| `tools/nav_sim.py` | simulated robot for trying it without the real one |

The relay passes speeds only while the panel's heartbeat is younger than 0.3 s, and slows or stops for what the lidar
sees. If the relay itself dies, the chassis keeps the last speed until the panel notices (about 0.1 s) and sends zero.
If panel and relay die together, nothing stops the chassis.

## Steps

- [x] 1. Nav2 configuration, tried in the simulation
- [x] 2. Relay between Nav2 and the wheels
- [x] 3. "Move to pose" in the panel
- [ ] 4. Tuning on the robot: speeds, the last metre, tolerances (in the simulation it ends within 2 cm), processor
      load
