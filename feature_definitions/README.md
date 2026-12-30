# Feature definitions

One file per feature, written **before** the code. A feature is cut into steps. Each step works on its own and
can be checked by hand, so that the next one starts only after the previous one is accepted.

Every definition has the same structure:

1. **Goal and use case**: what the user wants to do, in their words.
2. **Steps**: for each step *what* is built and *you check*, how the user can see for themselves that it works.
   Each step has a checkbox: `[ ]` open, `[x]` accepted by the user.
3. **Rules for all steps**: tests, safety, status messages.
4. **Open questions and assumptions**.

| Feature | State |
|---|---|
| [click_to_grip.md](click_to_grip.md): click on a thing in the video, the robot drives there and grips it | in progress, all 7 steps built (3 accepted; 1, 2, 4, 5, 6 and 7 not yet) |
| [navigation_panel.md](navigation_panel.md): 2D map and 3D world with the robot in the browser | in progress, steps 1 to 4 of 7 built, steps 2, 3 and 4 not yet accepted |
| [keyboard_control.md](keyboard_control.md): drive and look around with keyboard and mouse, like a first person game | steps 1 to 7 accepted |
| [put_into.md](put_into.md): put the held object into a container or behind an edge | in progress, steps 0 and 1 of 3 accepted, steps 2 and 3 built, not yet accepted |
| [responsiveness.md](responsiveness.md): workers spread across the processor cores, so that the app stays responsive | in progress, step 1 of 3 accepted |
| [gui_rework.md](gui_rework.md): one page with a strip of live previews and the chosen view large | implemented |
| [map_annotations.md](map_annotations.md): pose arrows, areas, containers and objects in the 2D map | in progress, all 4 steps built, step 4 not yet accepted |
| [map_memory.md](map_memory.md): the panel goes on with the map it had when it last ran | done, accepted |
| [move_to_pose.md](move_to_pose.md): the robot drives to a pose arrow of the 2D map | in progress, steps 1 to 3 of 4 accepted |
| [search_mode.md](search_mode.md): find objects and containers while driving, and note them in the 2D map | implemented |
| [put_into_closest.md](put_into_closest.md): an object of the 2D map is fetched and put into the closest container | implemented, works on the robot |
| [tidy_area.md](tidy_area.md): all objects of an area of the 2D map are put away, until it is stopped | implemented, works on the robot |

States: idea, planned, in progress (with the step), implemented.
