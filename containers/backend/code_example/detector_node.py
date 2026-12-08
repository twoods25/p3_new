"""detector_node: YOLO tracking on the newest frame. Replaces DetectionModel (yoloClass.py).

Subscribes
  camera/ptz_frame  (sensor_msgs/Image)  depth 1: while YOLO runs, newer frames replace older ones
Publishes
  detector/tracks   (std_msgs/String)    JSON {det_id, stamp, tracks:[{id, cls, conf, width, box}]}
                                         stamp = header.stamp of the frame YOLO ran on,
                                         tracks sorted by confidence, highest first
"""

import json
import os
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from ultralytics import YOLO
from pathlib import Path

from drone_interfaces.msg import PtzFrame
from code_example.credentials import MODEL

IMGSZ = int(os.environ.get('ENGINE_IMGSZ', '1280'))    # run002 drone model was trained at 1280: set 1280 for it
HALF = True   # True: 74 vs 123 ms per frame at 1280
TRACKER = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'botsort_p3.yaml')   # BoT-SORT, match_thresh 0.9
TRACK_CONF, PUBLISH_CONF = 0.1, 0.35   # weak boxes keep ids alive in the tracker; only sure ones are published


class DetectorNode(Node):
    def __init__(self):
        super().__init__('detector_node')
        pt = Path(MODEL)
        engine = pt.with_name(f'{pt.stem}_fp16_{IMGSZ}.engine')
        self.model = YOLO(str(engine), task='detect') if engine.exists() else YOLO(MODEL)
        self.det_id = 0
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(PtzFrame, 'camera/ptz_frame', self.on_image, qos)
        self.pub = self.create_publisher(String, 'detector/tracks', 5)
        self.get_logger().info(f'detector ready: {MODEL}')

    def on_image(self, msg: PtzFrame):
        img = msg.image
        frame = np.frombuffer(img.data, np.uint8).reshape(img.height, img.width, 3)
        result = self.model.track(frame, persist=True, conf=TRACK_CONF, tracker=TRACKER,
                                  imgsz=IMGSZ, #half=HALF, #Outcommet to not overflow terminal with "half" warning
                                  verbose=False)[0]
        self.det_id += 1
        out = {'det_id': self.det_id,
               'stamp': img.header.stamp.sec + img.header.stamp.nanosec * 1e-9,
               'tracks': tracks_of(result)}
        self.pub.publish(String(data=json.dumps(out)))


def tracks_of(result):
    b = result.boxes
    if b is None or not b.is_track:     # no detections, or not yet given a track id
        return []
    tracks = [{'id': i, 'cls': result.names[c], 'conf': round(p, 2), 'width': round(x2 - x1),
               'box': [x1, y1, x2, y2]}
              for i, c, p, (x1, y1, x2, y2) in zip(b.id.int().tolist(), b.cls.int().tolist(),
                                                   b.conf.tolist(), b.xyxy.tolist()) if p >= PUBLISH_CONF]
    return sorted(tracks, key=lambda t: t['conf'], reverse=True)


def main(args=None):
    rclpy.init(args=args)
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
