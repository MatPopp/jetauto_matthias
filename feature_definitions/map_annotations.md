# Map annotations

State: in progress. All steps are built, 0 to 3 accepted. Step 4 waits for your acceptance.

## Goal and use case

The 2D map becomes a planning tool: draw target poses as arrows with a right-click menu, mark areas in which objects
are searched for, and see containers and collectable things on the floor. They are detected later, elsewhere.

## Steps

Each step works alone and is accepted before the next one. Steps 0 to 3 use only the demo of the 2D map:
`.venv/bin/python -m jetauto_panel.navigation.map_demo`, `http://<robot-ip>:22225`.

### Step 0: Menu trial

- [x] done

Bokeh's `context_menu` can show other items depending on what is under the mouse (tried in Firefox). A long press on
a touch screen is not tried: the same actions are buttons beside the map.

### Step 1: Pose arrows and pose list

- [x] accepted

What: arrows as target poses, a right-click menu, an ordered pose list, saving under a name. "Move to pose" drives
only the simulated robot. Code: `navigation/annotations.py` (store and files), `navigation/map_editor.py`.

You check:
- "Add pose": press where the robot shall go, drag to where it shall look, release. The arrow is there.
- In both modes, the same with the right button: after the release a menu offers "Add pose", "Move to pose" and "Add to
  pose list". Closing the menu without a choice (click beside it, Esc) removes the arrow.
- Right-click on an arrow: "Move to pose", "Add to pose list", "Delete". On the empty map: "Add pose here".
- A click on an arrow selects it, the buttons beside the map do the same as the menu.
- Pose list: add several poses, move them up and down, remove one.
- "Move to pose": the robot turns, drives straight and turns to the arrow. Through furniture it refuses. "Stop" stops it.
- Reload the page and open a second browser: the same arrows and list.
- "Save as" with a name, delete some arrows, restart the demo, "Open" the name. An existing name is refused.

### Step 2: Areas of interest

- [x] accepted

What: areas of interest, in which objects are searched for later. Too small drawings are ignored, free-hand outlines are
closed and kept with few points.

You check:
- "Rectangle": drag from corner to corner. "Free-hand": draw around something, the outline closes on release.
- Right-click inside an area: "Rename area", "Delete area", "Add pose here".
- In "Select", a click inside an area selects it (the smallest one, if they overlap); rename and delete beside the map.
- Areas are still there after a reload, and after "Save as" and "Open".

### Step 3: Containers and floor objects

- [x] accepted

Placed and deleted by hand, or sent by a detector: `store.set_detections(source, items)`, in the app the topic
`/jetauto_panel/map_objects` (`std_msgs/String`, JSON `{"source", "frame", "objects": [{"id", "kind", "x", "y",
"label"}]}`). Each message replaces the markers of that source, a deleted one stays deleted. Another frame than the
shown one is refused. The topic is subscribed in step 4; until then `store.apply_message()` takes the text.

You check (containers are squares, objects are dots; the demo sends five, again every 2 s):
- Right-click on the empty map or in an area: "Add container here", "Add object here".
- Right-click on a marker: "Delete marker". A click selects it, "Delete" beside the map does the same.
- Delete one of the detected ones: it does not come back, also not after a restart of the demo.

### Step 4: Into the app

- [ ] accepted

In the view "2D map" of the panel, its controls in the side bar below the mapping buttons; the small preview only shows.
Files `NAME.annotations.json` beside the maps in `~/ros2_ws/src/slam/maps`, written with the map's "Save as";
`current.annotations.json` while unsaved. A new mapping starts empty, after asking, with a copy in
`~/.ros/annotation_backups`. "Move to pose" drives the robot there ([move_to_pose.md](move_to_pose.md)).

You check, in the panel:
- "2D map": the modes, arrows, areas, markers and menus work as in the demo; the preview shows them too.
- "2D mapping" with something drawn asks first and starts without it.
- Draw, "Save as": `NAME.annotations.json` is beside the map.
- `ros2 topic pub --once /jetauto_panel/map_objects std_msgs/msg/String "{data: '{\"source\": \"t\", \"frame\":
  \"map\", \"objects\": [{\"id\": 1, \"kind\": \"object\", \"x\": 0.5, \"y\": 0.0}]}'}"` while mapping (without:
  `\"odom\"`): a dot appears.
- After a restart of the panel the old drawings are there, with a note that they may not fit.

## Rules for all steps

- Positions are stored in metres in the map frame, never in pixels.
- Nothing here moves the real robot.

## Open questions and assumptions

- "Free-hand poses" means free-hand drawn areas.
- Later, as own plans: show a saved map (navigation_panel.md step 5), find the robot in it (localization), drive to a
  stored pose (step 7). Until then stored positions match the robot only while the same mapping runs. A file records
  whether it was made in the map (`map`) or without mapping (`odom`, shown with a warning).
