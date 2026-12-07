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
from std_msgs.msg import Empty, Float32MultiArray
from rclpy.executors import ExternalShutdownException
from code_example.credentials import (CAMERA_IP, CAMERA_USER, CAMERA_PASSWORD, V_MAX, FRAME_WIDTH as W, FRAME_HEIGHT as H)


KP = 1.0        #speed per unit of error (pixels)
TIMEOUT = 0.5   #seconds to wait for a new target before stopping the camera
DEADBAND = 0.03    #inside this error the camera does not move, to avoid jittering

def speeds(box):
    """Box (x1, y1, x2, y2) in pixels -> (pan, tilt) speed for continuouspantiltmove."""
    x1, y1, x2, y2 = box
    ex = ((x1 + x2) / 2 - W / 2) /(W/ 2)   #error in [-1, 1]
    ey = ((y1 + y2) / 2 - H / 2) /(H/ 2)   #error in [-1, 1]    

    clamp = lambda v: round(-V_MAX, min(V_MAX, v))   #clamp to [-V_MAX, V_MAX]
    return (0 if abs(ex) < DEADBAND else clamp(KP * ex * 100), 
            0 if abs(ey) < DEADBAND else clamp(KP * ey * 100))

class ControllerNode(Node):
    def __init__(self):
        super().__init__('controller_node')
        self.session = requests.Session()
        self.session.auth = HTTPDigestAuth(CAMERA_USER, CAMERA_PASSWORD)
        self.last_target = 0.0
        self.last_sweep = 0.0
        self.moving = False
        self.create_subscription(Float32MultiArray, 'target_coordinates', self.on_target, 5)
        self.create_subscription(Empty, 'ptz/stop', self.on_stop, 5)
        self.create_timer(0.1, self.watchdog)
        self.create_subscription(Float32MultiArray, 'ptz/sweep', self.on_sweep, 5)

    def on_target(self, msg):
        if not msg.data:   #empty array means lost target
            self.stop('lost target')
            return
        self.last_target = time.time()
        self.send(*speeds(msg.data[:4]))
                  
    def watchdog(self):
        last = max(self.last_target, self.last_sweep)
        if self.moving and time.time() - last > TIMEOUT:
            self.stop('no target or sweep for 1 Second')

    def stop(self, why):
        if self.moving or why == 'gui stop': #gui stop always goes out the rest only if moving
            self.get_logger().info(f'sending stop command to camera: {why}')
            self.send(0, 0)

    def on_stop(self, msg):
        self.stop('gui stop')

    def send(self, pan, tilt):
        try :
            self.session.get(f'http://{CAMERA_IP}/axis-cgi/com/ptz.cgi?continuouspantiltmove={pan},{tilt}', timeout=0.5).raise_for_status()
            self.moving = (pan, tilt) != (0, 0)
        except requests.exceptions.RequestException as e:
            self.get_logger().warning(f'PTZ send failed: {e}', throttle_duration_sec=2.0)

    def on_sweep(self, msg):
        if time.time() - self.last_target < TIMEOUT:
            return  #ignore sweep commands while tracking a target
        self.last_sweep = time.time()
        self.send(msg.data[0], msg.data[1])

def main(args=None):
    rclpy.init(args=args)
    node = ControllerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.send(0, 0)          # always stop the camera on exit
        node.destroy_node()
        rclpy.try_shutdown() 
    
if __name__ == '__main__':
    main()