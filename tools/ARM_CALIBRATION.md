# Calibrating the arm with the floor and a ball

The camera says where an object is, and the arm goes there. If the gripper still closes a few millimetres beside it, round and
flat objects are missed: the ball is only held if the gripper is at most about 5 mm off. These two tests measure how far off
it is. Only the arm moves.

| Test | Measures | Time | You need |
|---|---|---|---|
| Floor test | the height at which the fingertips touch the floor | a few minutes | a free floor |
| Ball test | how far forward or back, left or right the gripper closes beside its target | about 10 minutes | the orange ball (36 mm) |

**When:** after a servo, the gripper or the camera was taken off or replaced, or when the robot keeps missing to the same side.

## How the ball test works

The ball only rolls away in one direction: at right angles to the closing direction of the fingers.

- It rolls **away from the robot**: the gripper was too near. It rolls **towards the robot**: the gripper was too far.
- It is held: the gripper was right to about 5 mm. One held ball is therefore not a measurement.

So the program grips more and more beside the ball, to both sides, until it is missed. **The middle between the two edges is
where the gripper should have been.**

It does this at three angles of the wrist. An error of the arm or camera always points to the same side of the robot. An error of
the gripper itself turns with the wrist. Three angles tell the two apart:

| Servo 5 | Fingers close | Measures |
|---|---|---|
| 495 | left / right | forward / back |
| 120 | forward / back | left / right |
| 870 | forward / back, turned by half a turn | left / right, with the gripper the other way round |

## Before you start

- The floor in front of the robot is free: about 30 cm ahead and 20 cm to each side. The ball test needs a flat floor, or the ball rolls.
- **Somebody stands at the power switch.** Ctrl+C stops the test, and the arm goes up.
- The battery is charged.
- The panel and the normal start of the robot are off. Two programs must never command the arm at the same time.

## Steps

All commands run in the folder of the repository, with ROS 2 sourced (`source ~/.zshrc`).

**1. Start what the arm needs.** Nothing moves yet.

```
tools/arm_only.sh start
```

It refuses if a driver or the panel is already running.

**2. Look.** The arm goes to its imaging position and takes a picture. Check in it that the floor is free.

```
mkdir -p logs/calibration
.venv/bin/python tools/floor_test.py look logs/calibration/floor.jpg
```

**3. Floor test.** The arm touches the floor lightly at 5 places, 3 times each.

```
.venv/bin/python tools/floor_test.py press logs/calibration/floor.json
```

**4. Ball test.** Put the ball about 5 cm in front of the robot, in the middle.

```
.venv/bin/python tools/ball_calibration.py measure logs/calibration/ball.json
```

The program finds the ball again by itself after each try. If it has rolled too far, it asks you to put it back and waits.

**5. Enter the result.** At the end the ball test prints two lines like these:

```
config/grip_config.json: "correction_mm": [14.6, 8.4, 6.0] (measured with [14.0, 6.0, 6.0])
src/jetauto_panel/arm/geometry.py: _TIP_SIDE = -1.1 (measured with 1.5)
```

- Enter both values by hand in the files they name. They belong together. Note the old ones first.
- `correction_mm` is forward, left, up. The ball test never changes the third value. It should be about 1 mm more than the height at
  which the floor was felt.
- If it prints "Not enough for a correction", an edge is missing. Measure further with other distances and evaluate both files together:

```
.venv/bin/python tools/ball_calibration.py measure logs/calibration/more.json --wrists 870 --shifts -10,-14
.venv/bin/python tools/ball_calibration.py evaluate logs/calibration/ball.json logs/calibration/more.json
```

**6. Check.** Grip again with the new values, also at angles that were not measured:

```
.venv/bin/python tools/ball_calibration.py measure logs/calibration/check.json --wrists 495,308,682,120,870 --shifts 0,5,-5
```

At 0 mm the ball must always be held. At 5 mm it may be missed now and then. This run also ends with "Not enough for a correction".
That is fine, because it does not look for the edges.

**7. Run the tests** (`python3 tools/run_tests.py`). The keyboard control uses the same values and may no longer get down to the
floor. In that case, change `REACH` in `src/jetauto_panel/arm/tilt.py` by a few millimetres.

**8. End everything.**

```
tools/arm_only.sh stop
```

It must say "All ended".

## Trying it without the robot

With `--dry`, both tests run with a simulated arm in about 15 s. The simulated gripper is 17 mm too near, 11 mm too far right, and 4 mm
beside its own middle. The ball test should find this to about 1 mm.

```
.venv/bin/python tools/ball_calibration.py measure /tmp/dry.json --dry
.venv/bin/python tools/floor_test.py press /tmp/dry_floor.json --dry
```

## Results of 2026-12-29

The data is in `data/arm_calibration_2026_12_29/`. `evaluate` shows it again, and `tests/test_arm_calibration.py` checks the evaluation with it.

**Floor:** felt in 15 of 15 touches, at 4.8 ± 0.7 mm. The third value stayed at 6 mm.

**Ball**, with the values from before (14, 6, 6 and 1.5):

| Servo 5 | Held at | Missed at | Middle |
|---|---|---|---|
| 495 | 0, 4, 7 mm | −4, 10 mm | 3.2 mm forward |
| 120 | 0, 4, 7, 10 mm | −4, 14 mm | 5.0 mm left |
| 870 | −4, 0, 4 mm | −8, 7 mm | 0.2 mm right |

The old values were therefore close to an edge in two of three directions: 4 mm too near the robot was already a miss.
New values: 14.6, 8.4, 6 and −1.1.

**Check** with the new values: 12 of 15 grips held.

| Servo 5 | −5 mm | 0 mm | +5 mm |
|---|---|---|---|
| 495 | held | held | held |
| 308 | held | held | held |
| 682 | held | held | missed |
| 120 | missed | held | held |
| 870 | held | **missed** | held |

The miss at 870 and 0 mm is not explained. The ball lay 9 cm to the side, and the gripper did not touch it.

**Not measured:** a gripper tilted by more than 10°, and the accuracy far to the side.

## What can go wrong

- **Two programs move the arm.** This happened in the first runs: three tests ran at once, and their results were useless. Stopping
  `ros2 launch` can leave its children running. That is why there is a start and stop script and a lock.
- **The gripper looks as if it holds something, but is empty.** Close to the floor it cannot close completely. The test therefore grips
  9 mm above the floor, where it closes to 12 mm when empty. With the ball it stays 34 to 36 mm open.
- **23 mm between the fingers** means that the ball was only pinched at its edge. The evaluation counts this as missed.
- **The ball is not found.** The program looks for what is redder than the floor. Other red things in the picture confuse it, and so does
  very little light.
- **The recorded servo positions of a drive do not help.** The topic `/controller_manager/servo_states` only repeats the commands. The
  tests ask the servos themselves.
