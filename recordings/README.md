# Recordings

All recordings of the robot, and what came out of them. The raw data (400 MB) are **not in git**, only this list is: they lie in this folder on
the robot, in the worktree in which they were made. Copy them before you delete the worktree. What tests need is copied to `data/`.

**Whoever takes something from a recording adds it here:** the commit, and the places in the code.

## Tidying up (`tidying/`)

Made with `tools/record_tidying.py OUTDIR SECONDS` (only listens). `run.jsonl`: speeds, odometry, servos, lidar twice a second, maps, marks,
messages. `film_*.jpg`: small pictures, `event_*`: color and depth image at every message of the panel.
"First run" to "seventh run" are the names used in `feature_definitions/put_into_closest.md`.

| Recording | Date, length | Content, result | Commit | Used in |
|---|---|---|---|---|
| `run_1228_2231` | 12-28 22:31, 208 s | before the smooth movements: 4 of 4 put in, 35 s each | `86cef49` | times to compare with in `put_into_closest.md` |
| `run_1229_steps4` | 12-29 06:49, 247 s | first run: jerks, a cube pushed away, 2 put in | `86cef49` | `data/tidy_2026_12_29`, `tests/test_recorded_faults.py`, `drive/drive_process.py` |
| `run_1229_second` | 12-29 07:29, 379 s | second run: 8 put in, 2 of them empty | `86cef49` | `data/tidy_2026_12_29`, `tests/test_recorded_faults.py`, `search/memory.py` (`common_part`) |
| `run_1229_third` | 12-29 08:21, 922 s | third run: 11 put in | `86cef49` | `tests/test_third_run.py` |
| `run_1229_fourth` | 12-29 09:12, 716 s | fourth run: 12 put in | `86cef49` | `tests/test_fourth_run.py` |
| `run_1229_fifth` | 12-29 10:09, 626 s | fifth run: 11 put in, flat things missed | `83b3115`, `1a62f6a` | `tests/test_fifth_run.py`, `data/sixth_run`, `tests/test_sixth_run.py` |
| `run_1229_sixth` | 12-29 23:01, 882 s | sixth run: 13 put in, a third box that was none, lidar lost | `1a62f6a` | `data/sixth_run`, `tests/test_sixth_run.py`, `search/finder.py` (`COLORED`, `COVERED`), `search/memory.py` (`BARE`, `STANDS`), `robot/lidar_watch.py` |
| `run_1230_seventh` | 12-30 02:02, 747 s | seventh run: 13 of 13 put in, 50 s each. A box mark 55 instead of 33 cm long, blue pen never gripped, 26 stops | `14bca85`, `dbbf752`, `5abd469` | `data/seen_by_color`, `tests/test_by_color.py`, `tests/test_seventh_run.py`, `grip/by_color.py`, `search/memory.py` (`usual_size`), `drive/navigate.py` (`turns_least`), `drive/spot_driver.py` (`within_reach`) |
| `run_1230_eighth` | 12-30 04:41, 927 s | eighth run: 16 of 16 put in, 48 s each, 13 stops. Hung for two minutes before a box, a box mark jumped onto the other box, 19.6 s from the grip into the box | `bdb1708`, `551daa1`, `c21b500` | `data/eighth_run`, `tests/test_eighth_run.py`, `search/memory.py` (`EXCEEDS`, `INTO`), `drive/navigate.py` and `drive/spot_driver.py` (`UP_AT_MOST`), `grip/plan.py` (`dip`), `grip/put_into.py` (`STOPS`) |

`tidying/scripts_1229`: scripts that evaluated them, not maintained. `still.py`: how long nothing moved.

## Place of boxes (`boxes/`)

Made with `tools/record_boxes.py OUTDIR SECONDS`. Color and depth image of the same moment (up to 3 pairs per second while driving), every lidar
scan, all transforms, servos, map, marks, each with its time.

| Recording | Date, length | Content, result | Commit | Used in |
|---|---|---|---|---|
| `run_1230_0152` | 12-30 01:52, 78 s | two boxes, 36 s of driving. Cut before the USB dropout. Its map began with bad lidar data (two drivers) | `14bca85` | `search/lidar_box.py` (`MOUNT`), to compare with |
| `run_1230_0157` | 12-30 01:57, 204 s | **main recording:** two boxes and toys, 9.3 m around them, 240 image pairs | `be38633`, `14bca85` | `data/box_location`, `tests/test_box_location.py`, `search/lidar_box.py` (`MOUNT`), `search/search_node.py` (`IMAGE_LATE`, `SCAN_LATE`), `search/finder.py` (`LOW_BOX`, `BEHIND`) |
| `uncontrolled_1230_0153` | 12-30 01:53, 100 s | what was cut off: the USB hub dropped out, the robot drove on uncontrolled while the odometry stood still | | |

## Gripping, calibration, search

| Recording | Date | Content | Commit | Used in |
|---|---|---|---|---|
| `gripping/run_1228_2043` | 12-28 20:43 | 147 images with the grips tried by hand | `86cef49`, `1a62f6a`, `dbbf752` | `grip/grip_widget.py` (when fingers touch each other), grip search compared before and after a change |
| `calibration/floor_1229` | 12-29 10:40 | the gripper pressed on the floor | `83b3115` | `grip/grip_widget.py` (`feel_the_floor`), `tools/ARM_CALIBRATION.md` |
| `calibration/ball_1229` | 12-29 11:10 | the ball seen from many positions of the arm | `83b3115` | `data/arm_calibration_2026_12_29`, `arm/geometry.py`, `tests/test_arm_calibration.py` |
| `search/missed_objects_1228` | 12-28 10:08 | which objects the search missed, and why | `0eb2225` | `data/missed_objects_scene` |
| `search/old_map_1228` | 12-28 21:24 | a map with wrong entries | `7edf5ef` | none, kept as an example |

## Test data in git (`data/`)

| Folder | Since | From | Used in |
|---|---|---|---|
| `example_scene` | `4471c7a` | single image | `tests/test_grip_suggestion*.py`, `test_grip_execution.py`, `test_click_target.py` |
| `rope_mouse_scene`, `rope_mouse_slipped_scene` | `c6afdbe` | single images | `tests/test_grip_suggestion_fast.py`, `feature_definitions/grip_conditions.md` |
| `container_scene` | `c6afdbe` | single image | `tests/test_container.py`, `test_into_closest.py`, `scripts/compare_detectors.py` |
| `closed_box_scene`, `empty_scene`, `flat_scene`, `floor_objects_scene`, `touching_scene`, `views_1_scene` to `views_3_scene`, `wall_scene` | `8ce9a47` | single images, outlines checked by the user | `scripts/compare_detectors.py`, `reports/detection` |
| `removed_box_scene` | `8ce9a47` | single image | `tests/test_search_memory.py` |
| `missed_objects_scene` | `0eb2225` | `search/missed_objects_1228` | no test |
| `deep_container_scene`, `rim_not_seen_scene` | `0eb2225` | single images | `tests/test_into_closest.py` |
| `near_object_scene`, `taken_away_scene` | `7edf5ef` | single images | `tests/test_search_memory.py` |
| `put_into_runs` | `9d2d75d` | `tools/record_run.py`, 12-27, 5 runs (one is empty) | no test; `69c0e5f` was made from them |
| `tidy_2026_12_29` | `86cef49` | first and second run | `tests/test_recorded_faults.py` |
| `arm_calibration_2026_12_29` | `83b3115` | `calibration/ball_1229`, `floor_1229` | `tests/test_arm_calibration.py` |
| `sixth_run` | `1a62f6a` | fifth and sixth run | `tests/test_sixth_run.py` |
| `box_location` | `14bca85` | `boxes/run_1230_0157`, `tidying/run_1230_seventh` (toys) | `tests/test_box_location.py` |
| `eighth_run` | see there | `tidying/run_1230_eighth` | `tests/test_eighth_run.py` |
| `seen_by_color` | `dbbf752` | `tidying/run_1230_seventh`, `gripping/run_1228_2043` (screwdriver) | `tests/test_by_color.py` |
