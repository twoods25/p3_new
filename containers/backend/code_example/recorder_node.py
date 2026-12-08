"""recorder_node: writes the camera video + a JSON-lines log. Replaces Recorder (recorderClass.py).

Subscribes
  recorder/command   (std_msgs/Bool)   True = start a new recording, False = stop
  camera/ptz_frame  (drone_interfaces/PtzFrame)   PTZ frame, buffered by stamp
Publishes
  recorder/state     (std_msgs/Bool)   True while recording
Files: RECORDINGS/<date_time>.mp4 and .json (one row per frame: stamps, best box, locked box)
"""
import json
import os
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from drone_interfaces.msg import PtzFrame
from std_msgs.msg import Bool, Float64MultiArray, String

RECORDINGS = '/app/recordings'
FPS = 50   # = feed_node's rate; wrong value will make the video play too fast or too slow, but won't affect the log


class RecorderNode(Node):
    def __init__(self):
        super().__init__('recorder_node')
        self.writer = self.log = None
        self.frames = 0
        self.tracks = {'det_id': 0, 'stamp': 0.0, 'tracks': []}
        self.target = []
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PtzFrame, 'camera/ptz_frame_test', self.on_image, qos)
        self.create_subscription(String, 'detector/tracks_test', lambda m: setattr(self, 'tracks', json.loads(m.data)), 5)
        self.create_subscription(Float64MultiArray, 'target_coordinates', lambda m: setattr(self, 'target', list(m.data)), 5)
        self.create_subscription(Bool, 'recorder/command', self.on_command, 5)
        self.state_pub = self.create_publisher(Bool, 'recorder/state', 5)
        self.create_timer(1.0, lambda: self.state_pub.publish(Bool(data=self.log is not None)))

    def on_command(self, msg):
        self.close()
        if msg.data:
            os.makedirs(RECORDINGS, exist_ok=True)
            self.path = os.path.join(RECORDINGS, time.strftime('%Y-%m-%d_%H-%M-%S'))
            self.log = open(self.path + '.json', 'w')
            self.get_logger().info(f'recording to {self.path}.mp4')
        self.state_pub.publish(Bool(data=self.log is not None))

    def on_image(self, msg):
        if self.log is None:
            return
        img = msg.image
        frame = np.frombuffer(img.data, dtype=np.uint8).reshape((img.height, img.width, 3))
        if self.writer is None:   # made on the first frame, when the size is known
            self.writer = cv2.VideoWriter(self.path + '.mp4', cv2.VideoWriter_fourcc(*'mp4v'),
                                          FPS, (img.width, img.height))
        self.writer.write(frame)
        self.frames += 1
        t = self.tracks
        self.log.write(json.dumps({
            'frame': self.frames,
            'frame_stamp': round(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, 3),
            'box': [round(v, 1) for v in t['tracks'][0]['box']] if t['tracks'] else None,
            'det_id': t['det_id'], 'det_stamp': round(t['stamp'], 3),
            'target': [round(v, 3) for v in self.target]}) + '\n')
        if self.frames % 50 == 0:
            self.log.flush()      # lose at most 2 s of log if the program dies

    def close(self):
        if self.writer is not None:
            self.writer.release()
        if self.log is not None:
            self.log.close()
            self.get_logger().info(f'saved {self.frames} frames to {self.path}.mp4')
        self.writer = self.log = None
        self.frames = 0


def main(args=None):
    rclpy.init(args=args)
    node = RecorderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.close()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()