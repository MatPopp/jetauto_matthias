"""The actions on a spot of the camera picture, for both menus: the context menu of the picture
(tracking/click_target_widget.py) and the right-click menu of the keyboard control (drive/keyboard_actions.py)."""
LOOK, MOVE, GRIP = 'Look Here', 'Move Here', 'Grip Object'
PUT_NOW, PUT_HERE = 'Put down now', 'Put down here'

PICTURE_MENU = (LOOK, MOVE, GRIP, PUT_HERE)
KEYBOARD_MENU = (GRIP, MOVE, LOOK, PUT_NOW, PUT_HERE)
PUTS = (PUT_HERE,)              # carry the held object to the spot (grip/action.py: PutAction), greyed out without one
