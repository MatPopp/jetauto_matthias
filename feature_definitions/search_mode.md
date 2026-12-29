# Search mode

State: implemented, all steps accepted.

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
| Shorter than 10 mm (its long side), or more than 20 mm below the floor | Not noted, and dropped from older maps when the search starts |
| Nearer than 25 cm to the robot's middle, as under the camera in the imaging position | Noted if at least 5 mm high, or if it has hardly any depth readings and another color: else, lower there are floor joints, stains and what the gripper holds |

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
when their place is seen empty 5 times in a row, near enough and with nothing in front of it. The search looks at 2 images per
second, so that takes about 1.5 s and 2.5 s. An outline that cannot be
classified keeps an entry only where it stands out from the floor: the network sometimes outlines the whole floor. Without ROS, tested on saved and
simulated scenes (`search/memory.py`).

The robot's position is some cm off, which moves everything in an image in the same way. If three or more things fit known ones
after one common shift, the position is corrected by it before the finds are compared with the entries.
What is cut off at the edge of the image confirms an entry, but does not make a new one. What lies in a container is not noted.

### Step 3: Into the panel

- [x] accepted

What: a switch "Search" beside the 2D map with the number of finds, and the outlines of the things in the map and its preview.
A click on a thing shows its size and height.

- The switch starts and ends the search process `search/search_node.py` (log: `/tmp/jetauto_search.log`). Off, it needs no
  computing power. It is off when the panel starts and during a 3D mapping.
- The drawings in the map are the master copy: the search goes on with the things in it after off and on, a restart of the
  panel, "Open" and "Redraw map" (`search/search_control.py`). "New map" starts without any.
- A thing deleted by hand stays deleted until it has been taken away. Something new within about 10 cm of its place counts as
  the same thing. A button below the switch says how many are not shown for that reason, and shows them again.
- Without mapping the places drift while the robot drives, the panel says so.

Load, measured on 2026-12-28 with the panel and 2D mapping running (search off / on, 10 to 15 s each, not while driving
on purpose): processor 53 % / 68 % of all 8 cores, graphics unit 39 to 42 % / 45 %. The search process itself takes about
1.9 cores and 1.5 GB of memory.

To try it, with the panel of `~/jetauto_matthias` ended:

    cd ~/jetauto_search_mode && source ~/.zshrc && PYTHONPATH=src:$PYTHONPATH ~/jetauto_matthias/.venv/bin/python -m jetauto_panel

You check: start mapping, switch on "Search", drive around. Every thing appears once, at most 10 cm off. A second round
adds no duplicates. A thing taken away disappears when you look there again, a marker placed by hand stays.

## Rules for all steps

- Nothing here moves the robot.
- Servos are only asked for their position. Asking for voltage or torque ends the driver.

## Open questions and assumptions

- Things lower than about 1 cm are hard to see in the depth image. Step 1 shows whether another way finds them.
- Later, as own plans: classification, searching an area without a driver, gripping from the map.

### Marks of containers (2026-12-29)

The mark was the hull of all views and could only grow: a wrong position of the robot, or another box that had stood there, stayed in it.
Now each of its four edges is where most of the views have it that show this edge (near ones count more). A view that is cut off at the
edge of the image counts for the edges it shows. After 3 views of an edge the mark of an earlier search does not count for it any more, and
if the 5 newest views agree, older ones more than 8 cm beside are dropped: the container was moved. A box becomes a rectangle,
a round container keeps its shape. Views from nearer than 33 cm, or cut off and with less than 40 % of its area, do not count. More than 10 cm larger: only if the next image shows it, too. Recorded views as a test: `tests/test_recorded_faults.py`, `Marks`. Of two marks that overlap by more than half, the one seen last stays. A container is at least 8 cm wide and 3.5 cm high.

### Flat things and false containers (2026-12-29, sixth run)

- **Flat things:** what measures less than 5 mm is the floor if the camera is within 40 cm and has readings on at least half of it. From
  further away pens measure 2 - 5 mm, and a transparent bag has hardly any readings: they are noted if their color differs clearly
  from that of the floor around them (25 or more; pens 29 - 77, wood grain and shadows up to 23). Brightness does not count. Three
  close views decide against all others. Known mistake: a paper label that sticks out from a toy is a thing of its own.
- **A container that is partly hidden by something that stands before it makes no new mark.** It confirms one that is there.
- **A container goes** when at least half of its place shows floor in 5 images, and nothing stands there that belongs to no other container.
  Before, nothing at all could be in the way, which was never so between two boxes. The second condition keeps real ones whose mark is
  some cm off. Replayed with the recording: the false box goes, both real ones stay.

### Place and size of boxes (2026-12-30, seventh run and `recordings/boxes/run_1230_0157`)

- **Outline:** the region of the network reaches a few pixels beyond the far edge of a box, onto the wall behind it: 55 instead of 34 cm in single
  images. What lies clearly further back than the box is taken out with the depth image (`finder.without_background`, 25 ms per box).
- **Size of a box:** the middle of the views that show all of it. One that is cut off never changes it, it only tells the place, with the edges it
  shows. The 15 newest views tell the place. Another size counts after five views that agree. Round containers as before.
- **Lidar:** four times a second, also while the arm moves, boxes higher than 15 cm go to where the lidar sees two of their walls, by 10 cm at most
  (`search/lidar_box.py`, 3 ms). If all boxes in view move alike, the map has moved: the things within 1.5 m go along. Objects were seen 3 instead of 7 cm
  beside their place, boxes 1.5 instead of 5 cm (median of the recording).
- **Two boxes in one outline** (eighth run): the network outlined both as one while the robot stood before them, and the mark of one jumped onto the
  other. A view that is cut off and larger than the box is ignored, the size is kept wherever the box was seen, and no view and no lidar fit moves a
  container into another one (10 % overlap at most).
- **Angle between camera and lidar:** 3.0 degrees. The camera is the one that is turned (lidar and odometry agree within 0.5 degrees), with the arm. The lidar
  is converted to the camera (`lidar_box.MOUNT`), because gripping depends on it.
- **Times:** images come 41 ms, scans 18 ms later than the odometry says.
- **False low boxes:** a container lower than 6 cm has to fill 85 % of its convex outline. Two toys fill 40 - 71 %, real bowls 95 %.
