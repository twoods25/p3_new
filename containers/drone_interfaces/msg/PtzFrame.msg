std_msgs/Header header        # stamp = frame time T (PC clock, arrival minus video_delay)
sensor_msgs/Image image       # bgr8
float64 pan                   # degrees, raw (NaN until the first pose arrives)
float64 tilt                  # degrees, raw (NaN until the first pose arrives)
float64 zoom                  # 0-1, raw (NaN until the first zoom arrives)
bool pan_tilt_moving          # last known MoveStatus
bool zoom_moving              # last known MoveStatus
bool pose_held                # true if pan/tilt were held (no bracketing samples), not interpolated
