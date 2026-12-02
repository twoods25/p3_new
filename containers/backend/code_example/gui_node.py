"""gui_node: the web panel (same page and /state as GUIServer, guiClass.py), on port 8080.

Subscribes  detector/tracks, camera/position, target_coordinates, recorder/state
Publishes   lock/command (Int32, -1 = release), ptz/stop (Empty), recorder/command (Bool)
"""