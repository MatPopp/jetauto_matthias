# Map memory

The panel goes on with the map it had when it last ran.

## Behaviour

- A 2D mapping starts with the panel.
- If there is a last map, the robot first looks for its place in it, comparing the lidar with the saved walls. The map
  and its drawings are **shown only once the place is found**. Until then a line of text says what it is doing; driving
  by joystick is possible and helps (it looks again every 2 s).
- It takes a place only if the lidar fits it well and clearly better than any other place.
- The mapping then goes on in the loaded map: new areas and changes are added.
- The last map is saved every 20 s (only if the robot has moved) and when the mapping stops, also on Ctrl+C, in `~/.ros/jetauto_last_map`. The one loaded at the start
  is kept there as `previous.*`.
- Side bar of the 2D map: "New map" starts an empty one. "Open" loads a map saved with "Save as" (the robot looks for its
  place in it the same way). Maps saved before this feature hold only the picture and are not offered.
- A 3D mapping is not remembered.

## Size of the map

slam_toolbox keeps the scans, not a picture, so that it can correct old parts later (loop closure). The panel starts it
with `launch/slam_2d.launch.py`: a scan is kept only after the robot has moved 10 cm (vendor: every scan, the file grew
while the robot stood). Turning on the spot adds nothing, the position is corrected again once the robot drives.

Side bar of the 2D map:

- "Update map" (on at each start): off, slam_toolbox runs in its localization mode. The robot is found in the stored
  map, which does not change.
- "Find the robot": searches the stored map more thoroughly and starts the mapping again at the place found. It changes
  nothing if no place stands out.
- "Redraw map": a new empty map, the drawings are moved into it. The robot has to be shown at its right place.

The robot's gyro is zeroed in the first seconds after the robot software starts: it must not be moved then, else the
heading turns while it stands.

## Steps

- [ ] 1. 2D mapping starts with the panel
- [ ] 2. The last map is saved, found again and continued
- [ ] 3. "New map" and "Open"
- [ ] 4. Small map: 10 cm rule, "Update map", "Find the robot", "Redraw map"
