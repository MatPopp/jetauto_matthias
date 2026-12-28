# Responsive app: workers spread across the processor cores

State: step 1 is accepted. Steps 2 and 3 are open.

## Goal and use case

The app stays responsive while it calculates: the robot does not stand still waiting for a plan, and picture, buttons
and STOP react at once. Several workers are spread across the processor cores (8 on the Jetson Orin).

## Background

The panel is one Python process. Its threads share one core at a time (the GIL), so calculation, camera and sensor
messages and the web server slow each other down. Worker processes run in parallel, and Linux distributes them across
the cores; they are not pinned to a core.

Measured on the robot on 2026-12-27, before step 1:

| What | Value |
|---|---|
| Load of the panel process while running | about 1.1 cores |
| Of it, the thread that receives ROS messages | 40 to 45 % of a core |
| Planning for "Put into", in the panel | 8 to 23 s |
| The same calculation in a process without other work | 0.4 to 1 s |

Already in processes of their own: the grip suggestion node with its 6 workers, the camera and lidar drivers, the web
video server.

## Steps

### Step 1: Planner of "Put into / behind" in its own process

- [x] accepted

What: `grip/planner.py`, one worker process, started with the panel. It calculates where to stand, the way over the rim
and whether a click is within reach. STOP ends the waiting for a plan. If the worker dies, the panel calculates the plan
itself and starts a new worker.

| Action | Expected result |
|---|---|
| "Put into" with a drive | The object is inside; the phases with planning in the timing line take about 1 s each |
| STOP during "Planning ..." | The action ends, nothing moves |
| End of the panel | No worker process is left over |

### Log of messages and response times

`logs/panel.log` (`robot/run_log.py`): messages of the panel, warnings of all programs, every answer of the panel that took
longer than 0.5 s, and a summary each minute. It takes 10 MB at most, the oldest part is deleted. Nothing is written with
less than 1 GB free on the disk.

### Step 2: Find what else delays the app

- [ ] accepted

What: measurement on the running panel (`py-spy`, processor time per thread) during the actions and while idle. Result:
a list of the calculations and message streams that use the most time, and which of them move into a process of their
own. Candidates: the other planners (grip, "Put down here"), the path search around obstacles, decoding of camera and
sensor messages.

| Action | Expected result |
|---|---|
| Read the list | Every entry has a measured time and a proposal |

### Step 3: Move the entries of the list

- [ ] accepted

What: the entries chosen in step 2, one by one, each with a before and after time. Also: programs on the robot that the
app does not use are not running (`yolo_node` is switched off when the app starts, without changing the vendor software).

Built and measured on 2026-12-28, panel running and search on. Before: processor 92 % busy, search 3.3 cores, panel 0.7,
`self_driving` 0.7, `yolo_node` 0.16. After: processor 56 % busy, search 0.67 cores, panel 0.83, depth colouring 0.09, both
vendor programs off. Why the panel itself did not get less is open.

- The object search calculates with one thread. On a saved scene 110 ms instead of 132 ms per floor fit, with 47 ms
  instead of 349 ms of processor time and the same result.
- `yolo_node` and `self_driving` are ended at every start of the panel (`robot/services.py`, `stop_unused`).
- The depth picture is coloured in a process of its own (`robot/depth_colorizer.py`). It ends with the panel.

| Action | Expected result |
|---|---|
| Each moved calculation | Same result as before, shorter time in the timing line |
| Start of the panel with `yolo_node` and `self_driving` running | Both are off within about 10 s, the vendor's apps work as before after a restart of the robot |
