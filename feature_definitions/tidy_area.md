# Tidy area

State: implemented, works on the robot (last run 2026-12-30). The single checks below are not all confirmed.

## Goal and use case

I mark an area of the 2D map. The robot puts every object in it into its closest container by itself, tries again what did
not work, and goes on until I stop it. These runs also give test data for the search.

A right click in an area (rectangle or free-hand): "Tidy area". The containers may stand anywhere in the map.

## How it goes

`navigation/tidy.py` decides what comes next. `navigation/into_closest.py` does it, as for one object.

1. Next is the nearest object whose middle is in the area, that has been in the map at the same place for 1.5 s (also counted while something else is put away) and does not wait for a retry.
2. "Put into closest container".
3. Nothing left: it drives to a free place from which it sees as much of the area as possible (up to 1.3 m ahead, nothing
   in between), and waits there with the camera on the area. What the search notes meanwhile is put away. **What lies outside
   the view is not found**: the line above the map says how much of the area is in view.

The search is switched on with it if it is off. While the gripper is closed, it ignores what is nearer than 26 cm to the camera:
that may be the held object.

How quick and smooth it is depends on the stage, see `put_into_closest.md`.

## When something fails

One rule: try again, then try something else, and only then wait. While it waits it keeps looking, and goes on by itself.

| What | Then |
|---|---|
| Object not gripped, or not reached | The next object. This one again after 1 min, then after 2 |
| A servo is blocked on the way down | Up again, a new image and a grip in another direction. Blocked again: as above |
| The same object has failed three times | It is left alone until somebody moves it (10 cm), or the tidying is started again. The line above the map says how many and why |
| The mark of the container vanishes | It looks where it was, and puts the object in if it sees the rim |
| Not put in | Once more at the same container, from another side (45° or more). Then the next closest containers |
| No container worked | It drives to where it sees most of the area, looks around for 3 s with the object, and tries all containers again |
| Still none | It puts the object down on free floor in the area: 15 cm clear all around, and 50 cm (30 if there is no other place) from containers. Retry times as above |
| No place to put it down | Waits with the object in the gripper and says so. As soon as a container appears or changes in the map it goes on, else it tries again every 30 s |
| No container in the map, no map position, Nav2 or the lidar gone, the arm is used otherwise | Pauses, says why, goes on when that is over |
| The lidar sends nothing for 5 s, but is connected | The panel starts its driver again, 3 times at most, and says so at the top of the page (`robot/lidar_watch.py`). The robot drives on after 3 s with data |
| Things lie before all containers | What it holds is put on a free place at once. Then the things within 55 cm of a container come first: into it if there is a way, else aside. After the first one is in, the others are tried again without waiting |
| No page of the panel is open, for 3 s | Stops driving. An arm movement that has begun is finished. Goes on 3 s after a page is back |
| The arm does not get up again, two objects in a row were blocked, a servo or the board driver does not answer | **Ends.** |

An object that was interrupted by a pause does not count as failed. The retry times belong to the place of the object (10 cm),
as an object that was put down gets a new entry.

## Rules

- It ends with STOP, "Stop" beside the map, a touched drive joystick, keyboard control, when the area is deleted, and with the
  panel. A held object then stays in the gripper.
- It never starts by itself, also not after a restart of the panel.
- While it runs, "Move to pose" and "Put into closest container" are refused.
- The page answers the panel once a second over a connection of its own (`drive/page_alive.py`), also in a hidden tab. While a
  page is being opened, the panel does not answer for some seconds: then it pauses, too.
- Only objects in the map are avoided. The user stays near STOP until this has been accepted.

## On the page

The area has a thick green outline while it is tidied. The line above the map: "Tidying Area 3: 4 put away, 1 waits for a
retry. Put into closest container: driving to the object".

## You check

| Action | Expected result |
|---|---|
| 3 easy objects in the area, one outside | The 3 are put away, the other one stays. Then it waits with the camera on the area |
| Put another object into its view | It is put away too |
| One object that cannot be gripped | The others first, that one again after a minute |
| Close the page for 10 s while it drives | It stops after about 3 s and goes on after the page is back |
| Take the only container away, and its marker | It pauses and says why |
| The same while it holds something | It looks around, then puts the object down in the area |
| STOP, joystick, "Stop" beside the map | It ends at once each time |

## Not part of it

Driving around to look for overlooked things, sorting by kind, several areas at once. Recording for the test bench comes with
the test bench.
