# Put into closest container

State: done, works on the robot (ninth run, 2026-12-30: 13 objects put away in 11 minutes). Known faults: "Open" at the end.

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

## Quicker and smoother, in stages

State: all stages work on the robot, the panel starts with stage 4. For a lower one, to find a fault: `TIDY_STEPS=1` before the command
that starts the panel. Each stage contains those before it.

| Stage | What is different |
|---|---|
| 1 | Only the planning: it runs in a process of its own. The movements are as described above |
| 2 | Drives under 2.5 m with the robot's own driver instead of Nav2, up to 0.25 m/s and 0.9 rad/s, in any direction, turning on the way. It knows the objects, containers and walls of the map. If it finds no way or no room to turn, Nav2 goes on. Before a rectangular container the robot stands square to a side |
| 3 | From the grip into the container without a stop, see below |
| 4 | Backing off from the container goes over into the drive to the next object |

**In one go (stage 3)**, only if the way to the place before the container is under 1 m, straight, and has 21 cm free all along:

1. The robot sets off while the arm goes to where the camera sees the rim, and passes a place 47 to 54 cm before the edge.
2. It measures the rim on the way. It counts if two images in a row agree, or in one image if the robot stands there already (3 cm, 1.5 cm in height, 4°) and it is at most 15 cm from its
   place in the map. The direction of a
   rectangular one has to be the one in the map (7°). Images taken while the arm still swings or the robot turns faster than 0.3 rad/s do not count, nor a rim less than 29 cm from the camera: the
   filter that hides the held object (26 cm) would cut off its top, and it would seem up to 4 cm too low.
3. The arm goes up. Only then the robot drives nearer than 33 cm, straight on along the planned line.
4. The rim was not seen 1.5 s after it has arrived there: it looks standing still, as in stage 1. A second try after a failure is
   always one with a stop.

**Backing off (stage 4):** the arm does not move until the gripper is clear of the rim. If the robot cannot back off, the arm stays
up there, nothing else is driven, and it says so.

Backwards the lidar sees nothing. On ways back of more than 10 cm the robot first turns until the way is at most 80° to its side, and
turns to its final direction in the last 10 cm. Exceptions: backing off from a container (10 to 20 cm, until the gripper is clear of the
rim), and where there is no room to turn, there it creeps at 8 cm/s.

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

### For the stages, on the robot

Same arrangement each time (4 objects, one container), somebody at STOP, a page open. Record with `tools/record_tidying.py`.

| Stage | Check | Good |
|---|---|---|
| 1 | Pauses after gripping, before the container and after putting in | Under 1 s each, no lag of the page |
| 1 | Put an object down in the area by hand while it waits | The hand is away before the robot sets off (1.5 s) |
| 2 | Short drives at 0.25 m/s and 0.9 rad/s | Stops without jerk, at most 4 cm and 5° off; the object is under the camera |
| 2 | An object 15 to 20 cm beside the way, one next to the object it grips | Neither is touched, also when it turns |
| 2 | Way back of about 80 cm | It turns and drives sideways, 5 to 7 s |
| 2 | Held object at that speed | Does not slip |
| 2 | STOP, joystick, page closed: each while driving and while it turns | Stands within a second (page: 3 s) |
| 3 | The lines "Put into, rim on the way" in the log, against the line of the map | Height 20 to 30 mm above the map's, direction within 7° |
| 3 | How often "the rim was not seen on the way" | At most 1 of 4 |
| 3 | Arm and object over the rim, high and low container | At least 1 cm of air, no contact when it drives up |
| 3 | Round container, and an object close beside the way to the container | In, or the way with a stop. Nothing pushed |
| 3 | STOP and joystick before the rim is measured, and while it drives up | It ends, the object stays held |
| 4 | Setting off from the container | The arm does not move sideways or down before the gripper is out over the rim |
| 4 | Something 10 cm behind the robot when it wants to back off | It stays, the arm stays up, it says why |
| 4 | Search while an object is held | No new entry where the gripper is |
| all | 10 objects, one behind another, one just before the container | Not worse than before |

### After the first run on the robot (2026-12-29)

Recorded: overshooting, jerks, a container that was "not seen", a cube pushed away, and a container approached from its far side.

- **The robot's own driver has a process of its own** (`drive/drive_process.py`). In the panel it sent 4 to 6 speeds a second instead of 20.
  It stops the wheels if it hears nothing from the panel for 0.5 s, and at once when the panel is gone.
- **A short drive keeps the place in odometry it had when it set off.** The place in the map jumps by up to 10 cm while driving.
- **What is lower than 5 mm is not noted.** Gloss on the floor got into the map as things 0 mm high and blocked the way.
- **The rim may be 25 cm beside its place in the map** (was 15) and 5 cm lower to 9 cm higher, unless another container is nearer to it.
- **Before Nav2 drives, the robot moves away from what lies beside it**, so that Nav2 knows about all things.
- **Own driver:** if a way is too tight for the body it looks for a wider one at once, and gives up after 1 s (3 s without getting nearer).

The recorded situations are tests: `tests/test_recorded_faults.py`. `tools/tidy_sim.py` has the faults, too (`--slow`, `--ghosts`).

### After the second run (2026-12-29)

6 of 8 put in, two times with an empty gripper. Nothing moved 37 % of the time (48 % before).

- **The camera stays on the object while the robot drives there**, as with "Grip Object", and corrects the place it drives to (8 cm at
  most). If the object is then still more than 3.5 cm beside the best place to grip, the robot moves over it before the grip image.
- **Fingers that touch each other hold nothing.** They stop at 11 mm and resist, that counted as held: 33 of 248 recorded grips. The robot
  opens the gripper and tries once more. Narrower than expected alone says nothing: a thing of 17 mm is often expected to have 27.
- **Seen from the rim, a container shows only a part.** Views from nearer than 33 cm, and cut off ones with less than 40 % of its area, do not
  change its mark. A strip of 46 x 12 cm had replaced a box of 50 x 33 cm.
- **The robot turns before it backs up** (it hit a chair). Nav2 does not follow that rule: it drives only if the own driver finds no way,
  and then arrives forwards and turns there.
- **No long detours:** if the way of Nav2 becomes 1.5 m longer on the way, the drive ends, and another container is tried.

Limits: the lidar sees what is 11 cm above the floor, so the legs of a chair, but not a low seat.

| Check on the robot | Good |
|---|---|
| Drive to an object | The camera points at it all the way, one grip image is enough |
| Take the object away while the gripper goes down | "touch each other", it opens, looks once more, does not drive to the container |
| Way back past the chair | It turns first |
| Marks in the map after putting in | The size of the container stays |

### After the third run (2026-12-29)

11 of 11 put in, 25 - 30 s each if nothing went wrong, 42 s on average.

- **A box is approached square to one of its sides**, at a place along that side where nothing lies in the way: first with 21 cm around the
  robot's middle, else with 18. The tall container had been the nearest one six times and was used once: the robot stood at an angle to it,
  and "Put into" then wanted to drive over the things before it. Without such a place the other containers come first.
- **The arm aims at once for where the robot will stand.** It had aimed from where the robot set off, and swung out by up to 85 degrees.
  (Changed after the fourth run: the camera looked down at first.)
- **Small things are let go with the fingers side by side**, so that they do not stay lying on the lower finger. Small: up to 10 cm long in
  the map (`PutIntoConfig.small`). Longer ones stay parallel to the rim, they could get caught on it.
- **The robot turns the short way round**, and stands while it turns if its way bends to where the lidar does not see.
- **Backing off ends where the gripper is clear of the rim.** The robot brakes before that, not after it.
- **A container becomes more than 10 cm larger in the map only if two images in a row show it.**

| Check on the robot | Good |
|---|---|
| Things lie before the tall container | It drives to a free part of it, or at once to the other one |
| Drive to an object beside or behind the robot | The arm does not swing to the side first |
| Small thing over a tall container | The gripper turns, the thing falls at once |

### After the fourth run (2026-12-29)

12 put in, the first one finished by hand. It waited twice before a container that stood there (43 and 62 s), and ended once.

- **Two marks of one container become one, the one seen last.** The common area of two marks was calculated wrongly (none for 800 of 1341
  pairs), and the older mark stayed: so the right one vanished while the robot stood before the box. If a mark gets another number on the
  way, the robot goes on with that. If it vanishes, the robot still looks there, and puts it in if it sees the rim.
- **Long things are gripped across only:** longer than 5.7 cm and 1.3 times as long as wide in the map, at least 45 degrees from the long
  side. A mouse gripped lengthwise had blocked servo 3.
- **A servo that is blocked on the way down:** up again, a new image, and a grip in another direction (30 degrees or more).
- **Fingers that touch each other may hold a plastic bag.** They stay closed, the arm lifts, and the camera looks if the thing still lies on
  the floor (what sticks out there that did not before, within 8 cm). Only then it lets go.
- **The arm is lowered beside a container only when its way is clear of all of them**, with 4 cm to the side and 4.5 cm above the mark,
  also for where the robot turns and drives in the next moment. Checked against the map, so only as good as the marks.
- **The camera follows the object from the first moment**, up to 105 degrees to the side, while the robot turns.
- **The robot always brakes before the end of backing off,** and turns before it backs up on the way to a container, too. It looks at the
  container for the last 40 cm, else it could not measure the rim.
- **No container:** narrower than 8 cm, or lower than 3.5 cm. (4.5 cm was planned, but a real bowl measures 3.8 - 4.7 cm.)

How it goes on when something fails: `tidy_area.md`. Recorded situations as tests: `tests/test_fourth_run.py`. Provoked in
`tools/tidy_sim.py`: `--fault block`, `block-always`, `box`, `box-id`, `box-gone`.

| Check on the robot | Good |
|---|---|
| Drive to an object beside or behind the robot | The camera turns to it at once and stays on it, no swinging past |
| Mouse, pen | Gripped across |
| Plastic bag | Lifted, a short look, then it drives to the container with it |
| After a put-in | The gripper stays high until it is beside the box. Backs off about 12 cm, not 25 |
| Way to a container behind the robot | It turns first |

### After the fifth run (2026-12-29)

11 of 11 put in, 32 - 48 s each if nothing went wrong, 55 s on average. 11 of 16 grips held. The other five were a flat lighter (3) and a
ball (2). Two put-ins failed first.

- **Something flat is gripped with level fingers.** Up to 3.5 cm high, both fingertips have to be at the same height (3 mm at most between
  them): the lighter was missed with 9 - 11 mm, and held with 5. The gripper can only stand straight down near the robot, so the robot drives
  2.5 cm nearer, twice at most. Something long that points to the robot is gripped from the sides, where this is not needed, and the robot
  keeps a distance of 1 cm to it.
- **The gripper feels the floor** when it grips something flat: down in steps of 1 mm until servo 2 stays 3 steps further behind than in free
  air. Without a floor it stops 7 mm below where the floor should be, and grips as planned. Measured before: [ARM_CALIBRATION.md](../tools/ARM_CALIBRATION.md).
- **The arm was calibrated with the ball.** It had gripped 4 mm too near the robot and 2 mm too far right.
- **A box is a box with a corner missing in its mark**: if it reaches into three corners of the rectangle around it. Both failed put-ins had
  approached such a box over the missing corner, as if it was round.
- **Quicker:** grips are only planned within 20 cm of the wanted object. For "does it still lie there" the image is enough, no grips are
  planned. What the arm cannot do even at the top of the object is given up at once.
- **After moving away from things beside it, the robot first tries its own driver again**, then Nav2. Nav2 had taken 40 s altogether.
- **No drive goes on forever**: after 10 s and 10 s more for each metre it ends, and the robot goes on as after any other drive that failed.
- **The log shows the servos before closing**: "servos 1 - 5 before closing: sent ... read ...".

Recorded situations as tests: `tests/test_fifth_run.py`.

| Check on the robot | Good |
|---|---|
| Lighter, pen, ball | The gripper stands straight down, touches the floor lightly and holds it at the first try |
| Lighter that points to the robot | It is not pushed |
| Time at a flat object | At most one short drive before the image, no driving back |
| Both boxes | It drives to a side, never to a corner |

### After the sixth run (2026-12-29)

13 put in, 14 of 15 grips held, 45 s each, nothing moved for 36 % of the time. A third box stood in the map between the two real ones.

- **No container where only floor is seen.** The end of the grey box, seen past the cardboard one, had become a third box, and the robot went
  to it seven times. Before it puts something in, the camera now looks twice: if at least half of the place shows floor, and nothing stands
  there that does not belong to another container, the mark goes and the robot drives on to the next container. How the search avoids and
  removes such marks: [search_mode.md](search_mode.md). Never for a container placed by hand.
- **A container at which it did not work comes last** from then on, until something was put into it.
- **Things before all containers are cleared away first:** [tidy_area.md](tidy_area.md).
- **Putting down on the floor:** the distance is checked once more after arriving. The place of the robot in the map had been corrected on the
  way, it stood 12 cm too near, and the arm did not reach the place ("out of reach").
- **The gripper feels the floor** if the fingertips are planned up to 6 mm above it (3.5 before: that was never so, 3.7 - 5.5 were seen).
- **Quicker images:** the grip search outlined the floor by its color, which took 0.9 s of 1.1. Now 0.2 s instead of 0.8 (median of 146
  recorded images). The grips are planned in a process of their own.

Recorded situations as tests: `tests/test_sixth_run.py`. In `tools/tidy_sim.py`: `--scene blocked`, `--fault box-false`.

| Check on the robot | Good |
|---|---|
| Two boxes side by side, one partly behind the other | Two marks, no third one |
| Pens, lighter | In the map from about 1 m away. No marks on reflections and wood grain |
| Flat object | The gripper stops just above the floor and goes down in small steps |
| Things before both boxes | It puts the first one aside and clears the way |

### After the seventh run (2026-12-30)

13 of 13 gripped and put in, but 50 s each. 26 stops, most of them just before an object, 72 s of turning that was not needed, a blue pen never gripped.

- **Near enough is near enough.** 11 stops 2 - 5 cm before the end: what "stood in the way" was the thing to be gripped itself. If it cannot get nearer and
  the thing lies within 6 cm of where it should, the robot has arrived. "Grip" drives the last bit if it is more than 3.5 cm.
- **Another place around the thing.** 6 stops because the place was not free any more after the camera had seen the thing a bit elsewhere. Now the nearest
  free place around it is taken, in steps of 10 degrees, up to 60. The distances to other things are as before.
- **Sideways past something** with a corner of the robot in the way, instead of stopping. Also where only 2.5 - 5 cm/s would be allowed: the wheels
  do not turn then, and it stood there for 4 s.
- **It turns the short way.** Before it drives backwards it turns until the lidar sees the way. It did not look which side is quicker with regard to
  where it has to face at the end: before the container it turned 4.6 instead of 2 rad. Now the side with the least turning in all. The way at its side
  (95 degrees, the lidar sees 110) is enough. On a way around something it does not turn back as long as the way still bends.
- **What it stands beside is an obstacle, too.** What was within 2 cm of the body at the start did not count at all, else the robot could not
  have got away. Now only the search for a way leaves it out, the body does not drive over it.
- **The arm gets back from beside the robot.** From a tenth of all positions, turned far to the side and low, no way was found, every later drive
  failed with "lift it first", and tidying up was over (simulation "blocked": 0 of 9 things put in, now 9). Now it is raised there first.
- **In one go more often.** 7 of 12 times it was not tried, since something small lay beside the robot at the start. That does not matter if the way
  leads away from it.
- **The place before the box follows the lidar.** Three times it stood 4 - 9 cm too near and did not see the rim: the place was fixed in the odometry at the
  start, and that is off. Now it moves with the mark of the box, which the lidar corrects.
- **Pens are gripped by their color:** [grip_conditions.md](grip_conditions.md). Size and place of the boxes: [search_mode.md](search_mode.md).

Recorded situations as tests: `tests/test_seventh_run.py`, `test_by_color.py`, `test_box_location.py`.

| Check on the robot | Good |
|---|---|
| Arriving at an object | No stop just before it, no evading and starting again |
| From the object to the box | It turns once, by the short way, never nearly a full circle |
| Before the box | It puts in without stopping, in most cases |
| Blue pen | It is gripped across, the gripper goes down in small steps |
| Marks of the boxes | They keep their size, and lie on the boxes also after some minutes |

### After the eighth run (2026-12-30)

16 of 16 gripped and put in, 13 stops, 48 s each. From the grip until it was put in 19.6 s, 6 s of that nothing moved. One hang of two minutes.

- **No hang.** It stood at the place before the box and could not turn there, as two things lay beside it, and nothing ended that. Now it stops after 1 s,
  and another way is tried. Every drive up to a container has a time limit as well.
- **The mark of the grey box** jumped onto the other one: [search_mode.md](search_mode.md). 5 of the 13 stops happened while it was wrong.
- **No stop to look at a box that is known.** The height of its rim is remembered after the first object (measured 23 - 24 cm, the map says 20). From then
  on it drives into it in one go, also around things and from up to 2.5 m. The lidar has to see the front of the box where the map has it, right before the
  robot drives up to it, else it stops and looks as before. It corrects the distance until the robot stands. The camera sees the rim 23 mm further away
  than the lidar the wall below it (15 - 34 mm in ten cases), and the arm is adjusted to the camera, so this is measured for each box, too. A box with a
  flap that stands up is always looked at.
- **It plans while it drives** the last bit, and only dips into the box: [put_into.md](put_into.md), 3 and 4.
- **What comes next is calculated ahead:** the box and the place before it while the gripper closes, the next object while the arm lets go. It counts
  if nothing has moved by 2 cm until then.
- **It gets away from what it touches.** In the simulation it stood 1 mm in a box, and every way was blocked, also back.

Simulated, same six scenes before and after: 14.2 -> 9.6 s from the grip until it lets go (median), 29.6 -> 25.3 s per object. 65 of 65 objects put away
in twelve scenes.

**Ninth run (2026-12-30, not recorded, from the log of the panel):** 13 objects put in, 47 s each. From the grip until it was put in 15.1 s (median, the session before
21.1 s), 12 of 13 plans made on the way fitted. The first two took 45 and 60 s, as the way to the container was blocked. One object slipped from the gripper three times before it held.

**Open**, found and not changed:

- **A corner can touch the box:** right after backing off, the robot drives sideways and turns at the same time, and a corner can get up to 4 cm into the box (4 - 7 of 100 random
  cases of a simulation, before these changes, too). `drive/navigate.py` checks driving and turning one by one, and from where the robot is, not from where
  it will be. Checked from where it is 0.6 s later, no corner touched in 240 cases, and it took no longer.
- **Marks without an object**, 5 times in the ninth run "Nothing lies at the place": an object can have two marks and only one is removed after the grip,
  and old marks shift when the map is corrected. It then goes on with the next object.
- The camera and the arm are turned by 3 degrees against the lidar, and the odometry counts 10 % too much sideways (in Hiwonder's code).

Recorded situations as tests: `tests/test_eighth_run.py`. A known box, one that is gone, and one with things before it: `tests/test_in_one_go.py`.

| Check on the robot | Good |
|---|---|
| First object into each box | It stops and looks at the rim, as before |
| Every further one | It drives up without stopping, the arm rises on the way |
| Letting go | A short dip, open, up. The object falls into the box, not onto the rim |
| After the grip, and after letting go | It sets off at once |
| A box carried away while it holds something | It does not let go above the floor |
| Marks of the two boxes | They stay apart, also after some minutes |
