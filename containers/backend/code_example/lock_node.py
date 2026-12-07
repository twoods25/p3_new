"""lock_node: holds a lock on one tracked target and publishes where it is.

Subscribes
  camera/ptz_frame  (drone_interfaces/PtzFrame)   PTZ frame, buffered by stamp
  detector/tracks   (std_msgs/String)     JSON {stamp, det_id, tracks:[{id, cls, box}]}
  lock/command      (std_msgs/Int32)      track id to lock on, < 0 = release
Publishes
  target_coordinates (std_msgs/Float64MultiArray)
      [x1, y1, x2, y2, det_id, stamp, pan, tilt, zoom], or [] when the target is lost
      (pan/tilt/zoom = the camera's pose in that frame, NaN if unknown; controller_node's Kalman needs it)
"""
import json
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from drone_interfaces.msg import PtzFrame
from std_msgs.msg import Float64MultiArray, Int32, String

from code_example.lockClass import TargetLock

# Constants
MAX_AGE = 0.6        # seconds, max age of a frame to be used for tracking
STAMP_TOL = 0.005     # seconds, max difference between frame and tracks stamp to be considered the same frame
LOST_CONTINUE = 1.5   # s: target gone -> publish nothing, the controller keeps its last speed (as ptz_control.py)
SEARCH_TIME = 10.0    # s after the last sighting: give up and release the lock


class LockNode(Node):
    def __init__(self):
        super().__init__('lock_node')
        self.lock = TargetLock()
        self.frames = {}          # stamp (s) -> BGR frame
        self.poses = {}           # stamp (s) -> (pan, tilt, zoom) of that frame
        self.last_tracks = None   # latest detector/tracks message as a dict

        self.create_subscription(PtzFrame, 'camera/ptz_frame', self.on_image, qos_profile_sensor_data)
        self.create_subscription(String, 'detector/tracks', self.on_tracks, 5)
        self.create_subscription(Int32, 'lock/command', self.on_lock, 5)
        self.pub = self.create_publisher(Float64MultiArray, 'target_coordinates', 5)
        self.cmd_pub = self.create_publisher(Int32, 'lock/command', 5)   # -1 tells the GUI we let go
        self.last_seen = 0.0      # last time YOLO or the template found the target
        self.searching = False
        self.get_logger().info('lock_node ready')

    # ---------------------------------------------------------------- frames
    def on_image(self, msg):
        img = msg.image
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.frames[stamp] = np.frombuffer(img.data, dtype=np.uint8).reshape((img.height, img.width, 3))
        self.poses[stamp] = (msg.pan, msg.tilt, msg.zoom)
        for s in [s for s in self.frames if s < stamp - MAX_AGE]:
            del self.frames[s], self.poses[s]

    def frame_at(self, stamp):
        """The buffered frame YOLO ran on, or None. Raises ValueError if the buffer is empty."""
        best = min(self.frames, key=lambda s: abs(s - stamp))
        return self.frames[best] if abs(best - stamp) <= STAMP_TOL else None

    # ---------------------------------------------------------------- lock command
    def on_lock(self, msg):
        if msg.data < 0:
            self.lock.release()
            self.get_logger().info('released')
            return
        try:
            track = next(t for t in self.last_tracks['tracks'] if t['id'] == msg.data)
            frame = self.frame_at(self.last_tracks['stamp'])
            ok = self.lock.start(frame, tuple(track['box']), track['id'], track['cls'])
            self.last_seen, self.searching = time.time(), False
        except (TypeError, StopIteration, ValueError, AttributeError):
            ok = False   # no tracks yet, unknown id, empty buffer or frame already gone
        self.get_logger().info(f'lock {msg.data}: {"ok" if ok else "failed"}')

    # ---------------------------------------------------------------- tracking
    def on_tracks(self, msg):
        d = json.loads(msg.data)
        if self.frames: self.get_logger().info(f'yolo lag {max(self.frames) - d["stamp"]:.3f} s', throttle_duration_sec=2.0)
        self.last_tracks = d
        if not self.lock.is_locked():
            return                       # Acquire owns the camera until we lock
        frame = self.frame_at(d['stamp']) if self.frames else None
        pos = self.lock.update_cnn(frame, d['tracks'], search=self.searching)
        if pos is None and not self.searching:   # template is useless while zooming out (scale changes)
            pos = self.lock.update_template(frame)
        if pos is None:
            self.on_missing(time.time() - self.last_seen)
            return
        if self.searching:
            self.get_logger().info('found again')
        self.last_seen, self.searching = time.time(), False
        x1, y1, x2, y2 = pos
        pose = self.pose_at(d['stamp'])
        self.pub.publish(Float64MultiArray(
            data=[float(x1), float(y1), float(x2), float(y2), float(d['det_id']), float(d['stamp']), *pose]))

    def pose_at(self, stamp):
        """(pan, tilt, zoom) of the frame YOLO ran on, NaN if that frame is not buffered."""
        best = min(self.poses, key=lambda s: abs(s - stamp), default=None)
        ok = best is not None and abs(best - stamp) <= STAMP_TOL
        return tuple(float(v) for v in self.poses[best]) if ok else (float('nan'),) * 3


    def on_missing(self, gone):
        """Target not found in this detection. gone = seconds since the last sighting."""
        if gone < LOST_CONTINUE:
            return                                    # publish nothing: the camera keeps going
        if not self.searching:
            self.searching = True
            self.get_logger().info('lost: searching')
            self.pub.publish(Float64MultiArray(data=[]))   # controller: stop pan/tilt, zoom slowly out
        if gone > SEARCH_TIME:
            self.get_logger().info('lost: released')
            self.lock.release()                            # now, so the next detection does not come here again
            self.cmd_pub.publish(Int32(data=-1))           # tells the GUI (and our own on_lock) the lock is gone


def main(args=None):
    rclpy.init(args=args)
    node = LockNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()