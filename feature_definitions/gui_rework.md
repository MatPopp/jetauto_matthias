# GUI rework: preview strip and one large view

State: implemented, steps 1 to 4 are accepted.

## Goal and use case

One page like a presentation program: on the left a strip with small, live versions of all views, in the middle the
chosen one. Views: RGB camera, depth camera, 2D map, 3D map. The maps are carried over as they are and are extended
later. It replaces the main page and the `/navigation` page.

```
+------------------------------------------------------------------+
| STOP robot and arm          stop App          board alert        |
+---------+------------------------------------+-------------------+
| [RGB]   |                                    | side bar of the   |
| [Depth] |            chosen view             | chosen view       |
| [2D]    |                                    |                   |
| [3D]  ↕ |  click text / status (cameras)     |                 ↕ |
+---------+------------------------------------+-------------------+
```

| View | Side bar |
|---|---|
| RGB, depth | drive joysticks, arm (joysticks, sliders), grip buttons and picture |
| 2D map, 3D map | drive joysticks, mapping buttons |

The strip and the side bar scroll, and each can be closed and opened with the handle beside it; the view takes the room.
STOP is at the top and always visible.

## Steps

### Step 1: Layout with four live previews

- [x] accepted

What: `panels/slide_view.py` (no ROS) and the page in `app.py`. The previews are always up to date; the 2D map once a
second, the 3D map twice a second with new points every 10 s. The picture of a large camera view is only loaded while
that view is chosen, so that a browser stays within its limit of connections to the video server.

| Action | Expected result |
|---|---|
| Open the panel | Four previews that move, the RGB camera large |
| Click a preview | Its view is large, the preview is framed |
| Low window | The strip scrolls |
| Handle beside the strip or the side bar | It closes, the view gets wider; the handle opens it again |
| Click in the large RGB picture | As on the old main page |
| Keyboard control | The large picture takes the middle of the page, not the whole window; the control works as before |

### Step 2: Side bar per view

- [x] accepted

What: the controls of both old pages, shown by view.

| Action | Expected result |
|---|---|
| Every button, joystick and slider of the old pages | Works as before |
| Joysticks after changing the view and back | Work |
| STOP during an action, from every view | The action ends |

### Step 3: Depth view like the RGB view

- [x] accepted

What: click, right-click menu and full-screen keyboard control on the depth picture. Crosshair and rim line are shown in
both pictures, and the texts of a click are below both.

| Action | Expected result |
|---|---|
| "Grip Object" and "Put into / behind" from the depth picture | As from the RGB picture |
| Keyboard control from the depth view | The same control with the depth picture |

### Step 4: Clean up

- [x] accepted

What: remove unused code of the old pages (the second STOP button below the camera picture, the unused `VideoWidget`),
update the documentation of the maps.

## Assumptions and limitations

- The depth preview keeps the depth colouring running while a page is open, and the previews add Wi-Fi traffic and load
  on the robot. To be measured.
- The 3D preview is a second 3D drawing in the browser.
