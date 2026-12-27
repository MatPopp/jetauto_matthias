# Search mode

State: in progress. Steps 0 to 2 are accepted, of step 3 the search process, without the panel's side.

## Goal and use case

While I drive, the robot finds grippable objects on the floor and open containers and notes them in the 2D map with their
estimated shape, each thing once. Naming things (classification) comes later.

## Decisions

| Question | Decision |
|---|---|
| Detection | YOLOE-26s without words outlines the things, the depth camera measures them. Chosen from the report `reports/detection/` |
| Driving | By hand. Search mode is a switch and never moves the robot |
| A thing is gone (its place clearly seen empty several times) | Removed. Markers placed by hand are never removed |
| Closed boxes, furniture, too wide or unclear things | Not noted |

## Steps

### Step 0: Test scenes with known answers

- [x] accepted

What: `scripts/capture_scene.py NAME` saves what the robot sees as a scene in `data/`. `data/NAME/truth.json` holds the
outline of every thing in the image, its kind (`object`, `container`, `ignore` for furniture) and whether it is open.
`scripts/show_truth.py FOLDER` draws these answers into the pictures.

You check: the pictures with the answers, every thing outlined and named correctly.

### Step 1: Compare the ways

- [x] accepted

What: floor fit, YOLO, outline models and word-prompted models on all scenes: what they find, miss and invent, how exact
position and size are, how long they take. You choose the way.

You check: [the report](../reports/detection/README.md) and its pictures. Recommended: YOLOE-26s without words for the outlines,
the depth camera for position, size and "open at the top".

### Step 2: Memory of the map

- [x] accepted

What: many sightings of one thing become one entry with a growing outline. Entries appear after 3 sightings and disappear
when their place is seen empty 5 times in a row, near enough and with nothing in front of it. Without ROS, tested on saved and
simulated scenes (`search/memory.py`).

The robot's position is some cm off, which moves everything in an image in the same way. If three or more things fit known ones
after one common shift, the position is corrected by it before the finds are compared with the entries.
What is cut off at the edge of the image confirms an entry, but does not make a new one. What lies in a container is not noted.

### Step 3: Into the panel

- [ ] accepted

What: a switch "Search" beside the 2D map; outlines in the map.

- [x] built: the search process `search/search_node.py`. Its finds already appear in the map as points.
- [ ] open: switch, outlines and clearing with a new mapping, in `app.py`, `navigation/annotations.py`, `map_editor.py`.

Without the switch, in a terminal (Ctrl+C ends it, it moves nothing):

    cd ~/jetauto_search_mode && source ~/.zshrc && PYTHONPATH=src:$PYTHONPATH /usr/bin/python3 -m jetauto_panel.search.search_node --on

You check: start mapping, switch on "Search", drive around. Every thing appears once, at most 10 cm off. A second round
adds no duplicates. A thing taken away disappears when you look there again, a marker placed by hand stays.

## Rules for all steps

- Nothing here moves the robot.
- Servos are only asked for their position. Asking for voltage or torque ends the driver.

## Open questions and assumptions

- Things lower than about 1 cm are hard to see in the depth image. Step 1 shows whether another way finds them.
- Later, as own plans: classification, searching an area without a driver, gripping from the map.
