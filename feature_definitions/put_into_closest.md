# Put into closest container

State: in progress. Worked for some objects on the robot. The way to the object has been made simpler since
then, that is not yet tried.

## Goal

A right click on an object in the 2D map, "Put into closest container": the robot drives there, grips it and puts it into
the container that is closest to the object (straight line in the map, to its edge). Found by the search or placed by hand, both work.

## How it goes

Only actions that exist already, one after the other (`navigation/into_closest.py`). Before anything moves it checks in the
map that a container can be reached from the object, else it does not start to grip.

1. "Move to pose" straight to where the object lies under the camera's imaging position, 21 cm before the robot's middle. Left
   out if it stands there already. The arm goes to the imaging position at the same time, not to the travel pose.
2. In the imaging position, "Find grips", and the object nearest to its place in the map (6 cm at most) is
   gripped. The object then leaves the map.
   Nothing within 6 cm: the entry is wrong and is taken out of the map (the search may find something new there). If exactly
   one object lies within 15 cm of the spot, that one is gripped instead, its own entry leaves the map, and the line above the map
   says so. Pieces less than 4 cm apart count as one object. None, several, or one out of reach: it ends and says so.
3. "Move to pose" to a place 40 to 54 cm before the edge of the container, whichever is the shortest way. Left out if it stands
   38 to 68 cm before it, facing it. Nearer, the camera would be less than 20 cm from a high container and see no depth.
   While it drives there, the arm is not in the travel pose but in the one that points the camera at the rim from that place,
   drawn back: the camera 17 cm, the gripper at most 25 cm before the robot's middle. It moves again only to correct the aim.
   In both cases the last bit to the container has to be free at the robot's full width: other things and what the lidar has seen.
4. The spot to click on is on the front of the container, 3 cm below its rim, where the map has its edge. If there is no rim of
   an open container within 15 cm, the container is looked for in the depth image, up to 25 cm around its place in the map.
   The rim has to be as high as the map says (5 cm more or less), else it is another container. If it is not seen, the
   camera looks up and looks for a rim that is 6 cm, then 12 cm higher: the map's height can be too low (a box
   of 23 cm was noted with 17 cm).
5. "Put into / behind" at that pixel.

If the closest container cannot be reached, the next closest one is used, and the line above the map says so.

The line above the map says what it is doing and how it ended.

## Rules

- It ends at the first thing that does not work, and with STOP, "Stop" beside the map, a touched joystick or keyboard driving.
  An object that is held then stays in the gripper.
- Refused: something is in the gripper, no container in the map, the arm is busy, 3D mapping, and whatever "Move to pose"
  refuses (no mapping, no lidar data ...).
- Nav2 only knows what the lidar sees, 13 cm above the floor. While this drives, the map it plans on also has the other objects
  and containers of the 2D map (`/map_drive`), so it goes around them. Not those nearer than 24 cm when it sets off. "Put into"
  and "Move to pose" by itself do not do that.
- "Cannot be reached": no free place before it, no way around the other things, or Nav2 finds no way. If the robot is there and the
  opening is not seen or the arm does not get over the rim, no other container is tried.

## You check

| Action | Expected result |
|---|---|
| Object and container 1 to 2 m apart, nothing else around | The object is in the container, its marker is gone |
| Two containers | The one closer to the object |
| The closer one shut in by other things | The other one, and the line above the map says why |
| Every container shut in | It says so and does not grip |
| Take the object away by hand, then start at once | It says that nothing lies there, the marker is gone |
| The same with one other object 10 cm beside the spot | It takes that one and says so, both markers are gone |
| The same with two others, more than 4 cm apart | It grips neither and says so |
| STOP while driving, and while it carries the object | It stops, the object stays in the gripper |
| Another toy between robot and object | It drives around it or stops with the reason |
