"""position_node: asks the camera where it points, 5 times a second. Replaces PositionReader.

Publishes
  camera/position  (std_msgs/Float64MultiArray)  [pan, tilt, zoom, heading_deg, stamp]
                   nothing is published while the camera does not answer
"""

import time 

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
import requests
from requests.auth import HTTPDigestAuth

from code_example.credentials import CAMERA_IP, CAMERA_USER, CAMERA_PASSWORD

NORTH_OFFSET = 0.0  # degrees, to make the camera point north when heading is 0
INTERVAL = 0.2  # seconds, how often to ask the camera for its position


class PositionNode(Node):
    def __init__(self):
        super().__init__('position_node')
        self.session = requests.Session()
        self.session.auth = HTTPDigestAuth(CAMERA_USER, CAMERA_PASSWORD)
        self.pub = self.create_publisher(Float64MultiArray, 'camera/position', 5)
        self.create_timer(INTERVAL, self.poll)

    def poll(self):
        try:
            r = self.session.get(f'http://{CAMERA_IP}/axis-cgi/com/ptz.cgi?query=position', timeout=0.5)
            r.raise_for_status()
            v = dict(p.split('=', 1) for p in r.text.splitlines() if '=' in p)
            pan, tilt, zoom = float(v['pan']), float(v['tilt']), float(v['zoom'])
        except (requests.RequestException, KeyError, ValueError) as e:
            self.get_logger().warning(f'Failed to get camera position: {e}')
            return
        self.pub.publish(Float64MultiArray(data=[pan, tilt, zoom, (pan + NORTH_OFFSET) % 360, time.time()]))


def main(args=None):
    rclpy.init(args=args)
    node = PositionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()    