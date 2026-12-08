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
from std_msgs.msg import Empty, Float64MultiArray, Int32

from std_msgs.msg import Float32MultiArray
from rclpy.executors import ExternalShutdownException
from code_example.credentials import (CAMERA_IP, CAMERA_USER, CAMERA_PASSWORD, V_MAX, FRAME_WIDTH as W, FRAME_HEIGHT as H)
from code_example.pidClass import AxisPID


SPEED = 60      #PID output 1.0 -> this speed (old TRACK_SPEED); V_MAX still caps it
TIMEOUT = 2.0   #seconds without any target message before stopping (lock_node itself stops us after 1.5 s)
ZOOM_SEARCH = -10  #slow zoom out while lock_node searches for a lost target (-100..100)
# Auto zoom while locked, from ptz_control.py: target's share of the image, with hysteresis
ZOOM_SPEED = 20   # slow: the image is ~0.3 s late, so a fast zoom overshoots
ZOOM_IN_ENTER, ZOOM_IN_EXIT = 0.0005, 0.001   # zoom in below 0.05 %, stop at 0.1 % (~60x35 px drone); 0.4 % zoomed too far
ZOOM_OUT_ENTER, ZOOM_OUT_EXIT = 0.015, 0.01    # zoom out above 1.5 %, stop at 1 %
ZOOM_CENTER = 0.25  # zoom in only while the target is this close to the centre (error -1..1)


class ControllerNode(Node):

    def on_stop(self, msg):
        self.stop('gui stop')
        self.zoom(0)
        self.reset_pid()
        
    def __init__(self):
        super().__init__('controller_node')
        self.session = requests.Session()
        self.session.auth = HTTPDigestAuth(CAMERA_USER, CAMERA_PASSWORD)
        self.last_target = 0.0
        self.last_sweep = 0.0
        self.moving = False
        self.zooming = 0
        self.zoom_dir = 0         # auto zoom: +1 in, -1 out, 0 hold
        self.pan_pid, self.tilt_pid = AxisPID(), AxisPID()
        self.last_stamp = None    # stamp of the last detection, for dt
        self.create_subscription(Float64MultiArray, 'target_coordinates', self.on_target, 5)
        self.create_subscription(Empty, 'ptz/stop', self.on_stop, 5)
        self.create_timer(0.1, self.watchdog)
        self.create_subscription(Float32MultiArray, 'ptz/sweep', self.on_sweep, 5)
        self.create_subscription(Int32, 'ptz/zoom', lambda m: self.zoom(m.data), 5)   # GUI Shift/Ctrl

    def on_target(self, msg):
        if not msg.data:   #empty array means lost target: lock_node is searching
            self.stop('lost target')
            self.zoom(ZOOM_SEARCH)
            self.reset_pid()      # found again later: start fresh, no old I or D
            return
        self.zoom(self.auto_zoom(msg.data))
        self.last_target = time.time()
        self.send(*self.speeds(msg.data))

    def speeds(self, data):
        """[x1, y1, x2, y2, det_id, stamp] -> (pan, tilt) speed for continuouspantiltmove."""
        x1, y1, x2, y2, _, stamp = data[:6]
        ex = ((x1 + x2) / 2 - W / 2) / (W / 2)   #error in [-1, 1], + = target right
        ey = ((y1 + y2) / 2 - H / 2) / (H / 2)   #error in [-1, 1], + = target low
        dt = 0.0 if self.last_stamp is None else min(0.5, max(0.02, stamp - self.last_stamp))
        self.last_stamp = stamp
        clamp = lambda v: round(max(-V_MAX, min(V_MAX, v * SPEED)))
        return clamp(self.pan_pid.update(ex, dt)), clamp(-self.tilt_pid.update(ey, dt))   # - : + tilt = up

    def auto_zoom(self, data):
        """Zoom speed from the box's share of the image, with hysteresis so it does not flicker."""
        x1, y1, x2, y2 = data[:4]
        a = max(0.0, x2 - x1) * max(0.0, y2 - y1) / (W * H)
        if (self.zoom_dir > 0 and a >= ZOOM_IN_EXIT) or (self.zoom_dir < 0 and a <= ZOOM_OUT_EXIT):
            self.zoom_dir = 0
        if self.zoom_dir == 0:
            self.zoom_dir = 1 if a < ZOOM_IN_ENTER else -1 if a > ZOOM_OUT_ENTER else 0
        centred = abs((x1 + x2) / W - 1) < ZOOM_CENTER and abs((y1 + y2) / H - 1) < ZOOM_CENTER
        return 0 if self.zoom_dir > 0 and not centred else self.zoom_dir * ZOOM_SPEED

    def reset_pid(self):
        self.pan_pid.reset()
        self.tilt_pid.reset()
        self.last_stamp = None
        self.zoom_dir = 0
                  
    def watchdog(self):
        last = max(self.last_target, self.last_sweep)
        if self.moving and time.time() - last > TIMEOUT:
            self.stop('no target or sweep for 1 Second')

    def stop(self, why):
        if self.moving or why == 'gui stop': #gui stop always goes out the rest only if moving
            self.get_logger().info(f'sending stop command to camera: {why}')
            self.send(0, 0)
            self.zoom(0)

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
            if speed == 0 and self.zooming:   # zoom just stopped: AF off/on makes the camera search focus again
                for af in ('off', 'on'):
                    self.session.get(f'http://{CAMERA_IP}/axis-cgi/com/ptz.cgi?autofocus={af}', timeout=0.5).raise_for_status()
            self.zooming = speed
        except requests.exceptions.RequestException as e:
            self.get_logger().warning(f'PTZ zoom failed: {e}', throttle_duration_sec=2.0)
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