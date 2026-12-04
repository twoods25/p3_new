"""controler_node: turns the locked taget's box into ptz speed commands.
Replaces the old TargetCalculator (target_calculator.py) and the old PTZ controller (ptz_controller.py).

Moves the camera ONLY While lock_node publishes a target.
Subscribes
  target_coordinates (std_msgs/Float32MultiArray)  [x1, y1, x2, y2, det_id, stamp,],[] =lost
  ptz/stop (std_msgs/Empty)  GUI stop button
  sends VAPIX continuouspantiltmove=<pan>,<tilt> (-100..100)
  stops on lost taget on target for timeout, or on GUI stop button or on ptz/stop, on shutdown.
  """



import time 

import rclpy
import requests
from requests.auth import HTTPDigestAuth
from rclpy.node import Node
from std_msgs.msg import Empty, Float64MultiArray

from code_example.credentials import (CAMERA_IP, CAMERA_USER, CAMERA_PASSWORD, V_MAX, FRAME_WIDTH as W, FRAME_HEIGHT as H)


KP = 1.0        #speed per unit of error (pixels)
TIMEOUT = 2.0   #seconds without any target message before stopping (lock_node itself stops us after 1.5 s)
ZOOM_SEARCH = -10  #slow zoom out while lock_node searches for a lost target (-100..100)
DEADBAND = 0.03    #inside this error the camera does not move, to avoid jittering




def speeds(box):
    """Box (x1, y1, x2, y2) in pixels -> (pan, tilt) speed for continuouspantiltmove."""
    x1, y1, x2, y2 = box
    ex = ((x1 + x2) / 2 - W / 2) /(W/ 2)   #error in [-1, 1]
    ey = ((y1 + y2) / 2 - H / 2) /(H/ 2)   #error in [-1, 1]

    clamp = lambda v: round(max(-V_MAX, min(V_MAX, v)))   #clamp to [-V_MAX, V_MAX]
    return (0 if abs(ex) < DEADBAND else clamp(KP * ex * 100), 
            0 if abs(ey) < DEADBAND else clamp(-KP * ey * 100))

class ControllerNode(Node):

    def on_stop(self, msg):
        self.stop('gui stop')
        self.zoom(0)
        
    def __init__(self):
        super().__init__('controller_node')
        self.session = requests.Session()
        self.session.auth = HTTPDigestAuth(CAMERA_USER, CAMERA_PASSWORD)
        self.last_target = 0.0
        self.moving = False
        self.zooming = 0
        self.create_subscription(Float64MultiArray, 'target_coordinates', self.on_target, 5)
        self.create_subscription(Empty, 'ptz/stop', self.on_stop, 5)
        self.create_timer(0.1, self.watchdog)

    def on_target(self, msg):
        if not msg.data:   #empty array means lost target: lock_node is searching
            self.stop('lost target')
            self.zoom(ZOOM_SEARCH)
            return
        self.zoom(0)
        self.last_target = time.time()
        self.send(*speeds(msg.data[:4]))
                  
    def watchdog(self):
        if self.moving and time.time() - self.last_target > TIMEOUT:
            self.stop(f'no target for {TIMEOUT} s')

    def stop(self, why):
        if self.moving or why == 'gui stop': #gui stop always goes out the rest only if moving
            self.get_logger().info(f'sending stop command to camera: {why}')
            self.send(0, 0)

    def send(self, pan, tilt):
        try :
            self.session.get(f'http://{CAMERA_IP}/axis-cgi/com/ptz.cgi?continuouspantiltmove={pan},{tilt}', timeout=0.5).raise_for_status()
            self.moving = (pan, tilt) != (0, 0)
        except requests.exceptions.RequestException as e:
            self.get_logger().warning(f'PTZ send failed: {e}', throttle_duration_sec=2.0)

    def zoom(self, speed):
        """continuouszoommove, sent only when the speed changes."""
        if speed == self.zooming:
            return
        try:
            self.session.get(f'http://{CAMERA_IP}/axis-cgi/com/ptz.cgi?continuouszoommove={speed}', timeout=0.5).raise_for_status()
            self.zooming = speed
        except requests.exceptions.RequestException as e:
            self.get_logger().warning(f'PTZ zoom failed: {e}', throttle_duration_sec=2.0)

def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown() 
    
if __name__ == '__main__':
    main()