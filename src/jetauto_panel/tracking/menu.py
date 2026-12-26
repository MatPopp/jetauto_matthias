"""The actions on a spot of the camera picture, for both menus: the context menu of the picture
(tracking/click_target_widget.py) and the right-click menu of the keyboard control (drive/keyboard_actions.py)."""
LOOK, MOVE, GRIP = 'Look Here', 'Move Here', 'Grip Object'
PUT_NOW, PUT_HERE, PUT_INTO = 'Put down now', 'Put down here', 'Put into / behind'

PICTURE_MENU = (LOOK, MOVE, GRIP, PUT_HERE, PUT_INTO)
KEYBOARD_MENU = (GRIP, MOVE, LOOK, PUT_NOW, PUT_HERE, PUT_INTO)
PUTS = (PUT_HERE, PUT_INTO)              # carry the held object to the spot (grip/action.py: PutAction), greyed out without one
