"""sweep_node: sweeps the sky with the camera until the detector sees something.

Sweeps one tilt row at a time, from tilt_min to tilt_max in tilt_step steps.
pan_width 360 = {"pan_center": 180, "pan_width": 60} Holds while the detector reports tracks or lock_node tracks a target,
resumes after RESUME_AFTER seconds with neither.

Settings are ROS parameters, changeable live by `ros2 param set` or from the GUI.

Subscribes
  camera/position    (std_msgs/Float64MultiArray)    [pan, tilt, zoom, heading, stamp] from position_node
  detector/tracks    (std_msgs/String)               JSON {tracks:[...]}
  target_coordinates (std_msgs/Float64MultiArray)    non-empty = lock_node is tracking
  sweep/config       (std_msgs/String)               JSON, any subset of DEFAULTS, e.g. {"pan_speed": 40}
  ptz/stop           (std_msgs/Empty)                stop button: sets enabled = false
Publishes
  ptz/sweep          (std_msgs/Float32MultiArray)    [pan, tilt] speed (-100..100) for controler_node
  sweep/state        (std_msgs/String)               JSON {settings..., sweeping, row, rows, pan, tilt}, 1 Hz
"""
import json
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Empty, Float32MultiArray, Float64MultiArray, String

TILT_KP = 3.0       #Tilt speed per degree of tilt error
TILT_TOL = 2.0      #Tilt error tolerance in degrees
RESUME_AFTER = 3.0  #Seconds with nothing seen before sweeping again
IGNORE = {'bird'}   # detected classes that do not stop the sweep


DEFAULTS = {
    'enabled': True,
    'pan_speed': 30.0,      # 1..100
    'pan_center': 0.0,      # compass degrees to sweep around, 0 = N, 90 = E
    'pan_width': 180.0,     # total sweep width in degrees, 360 = full circles
    'tilt_min': 10.0,       # degrees, camera's raw tilt
    'tilt_max': 50.0,
    'tilt_step': 20.0,
}


def tilt_rows(lo, hi, step):
    """Tilt rows from lo to hi (inclusive) in step increments; [lo] if hi < lo."""
    step = max(1.0, step)
    n = int((hi - lo) // step) + 1 if hi >= lo else 1
    return [lo + i * step for i in range(n)]


def pan_delta(prev, now):
    """Pan step in degrees, correct across the -180/180 wrap."""
    return (now - prev + 180.0) % 360.0 - 180.0


class SweepNode(Node):
    def __init__(self):
        super().__init__('sweep_node')
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)

        self.pan = self.tilt = self.heading = None  # latest camera pose, degrees
        self.pos_stamp = 0.0
        self.prev_pan = None
        self.turned = 0.0             # degrees panned on the current row (full-circle mode)
        self.direction = 1            # +1 / -1 (back-and-forth mode)
        self.row = 0
        self.last_seen = 0.0          # time of the last detection or lock target
        self.sweeping = False

        self.create_subscription(Float64MultiArray, 'camera/position', self.on_position, 5)
        self.create_subscription(String, 'detector/tracks', self.on_tracks, 5)
        self.create_subscription(Float64MultiArray, 'target_coordinates', self.on_target, 5)
        self.create_subscription(String, 'sweep/config', self.on_config, 5)
        self.create_subscription(Empty, 'ptz/stop', self.on_stop, 5)
        self.pub = self.create_publisher(Float32MultiArray, 'ptz/sweep', 5)
        self.state_pub = self.create_publisher(String, 'sweep/state', 5)
        self.create_timer(0.1, self.tick)
        self.create_timer(1.0, self.publish_state)
        self.get_logger().info('sweep_node ready')

    def p(self, name):
        return self.get_parameter(name).value

    def rows(self):
        return tilt_rows(self.p('tilt_min'), self.p('tilt_max'), self.p('tilt_step'))

    # ---------------------------------------------------------------- GUI
    def on_config(self, msg):
        try:
            cfg = json.loads(msg.data)
            params = [Parameter(k, value=bool(v) if k == 'enabled' else float(v))
                      for k, v in cfg.items() if k in DEFAULTS]
        except (ValueError, TypeError, AttributeError) as e:
            self.get_logger().warning(f'bad sweep/config: {e}')
            return
        self.set_parameters(params)
        self.get_logger().info(f'config: {cfg}')
        self.publish_state()

    def publish_state(self):
        state = {name: self.p(name) for name in DEFAULTS}
        state.update(sweeping=self.sweeping, row=self.row, rows=self.rows(), pan=self.pan, tilt=self.tilt)
        self.state_pub.publish(String(data=json.dumps(state)))

    # ---------------------------------------------------------------- inputs
    def on_position(self, msg):
        self.pan, self.tilt, self.heading, self.pos_stamp = msg.data[0], msg.data[1], msg.data[3], msg.data[4]
    
    def on_tracks(self, msg):
        try:
            tracks = [t for t in json.loads(msg.data)['tracks'] if t.get('cls') not in IGNORE]
        except (ValueError, TypeError, KeyError, AttributeError) as e:
            self.get_logger().warning(f'bad detector/tracks: {e}')
            return
        if tracks:
            self.seen(str(tracks[0]))

    def on_target(self, msg):
        if msg.data:
            self.seen('lock target')

    def seen(self, what):
        self.last_seen = time.time()
        self.halt(what)

    def halt(self, why):
        if self.sweeping:
            self.sweeping = False
            self.send(0.0, 0.0)
            self.get_logger().info(f'stopped sweep: {why}')

    # ---------------------------------------------------------------- sweep
    def offset(self):
        """Degrees the camera is from pan_center, -180..180 (negative = left of center)."""
        return pan_delta(self.p('pan_center'), self.heading)
    
    def tick(self):
        if self.pan is not None and time.time() - self.pos_stamp > 1.0:
            self.halt('no camera position')
            return
        
        if not self.p('enabled'):         # also catches `ros2 param set`, not just the GUI
            self.halt('disabled')
            return
        if not self.sweeping:
            if self.pan is None or time.time() - self.last_seen < RESUME_AFTER:
                return
            self.sweeping = True
            self.prev_pan, self.turned = self.pan, 0.0
            self.direction = 1 if self.offset() < self.p('pan_width') / 2 else -1
            self.get_logger().info(f'sweeping, row {self.row}')

        rows = self.rows()
        self.row %= len(rows)
        err = rows[self.row] - self.tilt
        if abs(err) > TILT_TOL:           # get onto the row first, then pan
            self.send(0.0, max(-100.0, min(100.0, TILT_KP * err)))
            self.prev_pan = self.pan
            return

        half = self.p('pan_width') / 2
        if self.p('pan_width') >= 360.0:                       # full circles
            self.turned += abs(pan_delta(self.prev_pan, self.pan))
            if self.turned >= 360.0:
                self.next_row(rows)
        elif (self.direction > 0 and self.offset() >= half) or \
            (self.direction < 0 and self.offset() <= -half):  # back and forth around pan_center
            self.direction = -self.direction
            self.next_row(rows)
        self.prev_pan = self.pan
        self.send(self.direction * abs(self.p('pan_speed')), 0.0)

    def next_row(self, rows):
        self.row = (self.row + 1) % len(rows)
        self.turned = 0.0
        self.get_logger().info(f'next row {self.row} at {rows[self.row]} deg')

    def send(self, pan, tilt):
        self.pub.publish(Float32MultiArray(data=[float(pan), float(tilt)]))

    def on_stop(self, msg):
        self.set_parameters([Parameter('enabled', value=False)])
        self.halt('stop command')
        self.publish_state()

def main(args=None):
    rclpy.init(args=args)
    node = SweepNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()