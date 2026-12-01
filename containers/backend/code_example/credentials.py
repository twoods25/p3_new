# Credentials for the Axis PTZ camera and other configuration parameters
CAMERA_IP = "169.254.249.223"
CAMERA_USER = "peter"
CAMERA_PASSWORD = "e5epFE7YdfQjM5D"  # replace with the camera password

#Display parameters
IR_BOOL = False  # True for IR on, False for IR off
FRAME_WIDTH = 1920
FRAME_HEIGHT = 1080

#Controller parameters
V_MAX = 70
MAX_ACCEL = 100     # hastighedsenheder pr. sekund² (hæv = mere aggressiv)
MOTION_HZ = 20      # hvor ofte køreren opdaterer
STEP = 10  # degrees to move per command
SPEED = 50 # Speed of movement, 1-100

#Yolo model path and confidence threshold - test model using hands detection.
MODEL = "/app/models/uav_types_yolo26m_run002.pt"
DEFAULT_CONFIDENCE = 0.8
