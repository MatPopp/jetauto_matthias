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

| Action | Expected result |
|---|---|
| Each moved calculation | Same result as before, shorter time in the timing line |
| Start of the panel with `yolo_node` running | `yolo_node` is off, the vendor's apps work as before after a restart of the robot |
