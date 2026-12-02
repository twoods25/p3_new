"""position_node: asks the camera where it points, 5 times a second. Replaces PositionReader.

Publishes
  camera/position  (std_msgs/Float64MultiArray)  [pan, tilt, zoom, heading_deg, stamp]
                   nothing is published while the camera does not answer
"""