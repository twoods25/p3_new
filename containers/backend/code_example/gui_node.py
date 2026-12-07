"""gui_node: the web panel (same page and /state as GUIServer, guiClass.py), on port 8080.

Subscribes  detector/tracks, camera/position, target_coordinates, recorder/state
Publishes   lock/command (Int32, -1 = release), ptz/stop (Empty), recorder/command (Bool)
"""

import json
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from flask import Flask, Response, jsonify, request, send_from_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, Empty, Float64MultiArray, Int32, String, Float32MultiArray
from werkzeug.serving import make_server

from drone_interfaces.msg import PtzFrame


PORT = 8080
VIDEO_FPS = 15      # frames per second sent to the browser (camera gives 50)
VIDEO_WIDTH = 960   # px; smaller = less CPU and network
MAX_AGE = 3.0  # s; older than this, the GUI will show "no data" for the camera position and target coordinates




class GuiNode(Node):
        def __init__(self):
            super().__init__('gui_node')
            self.tracks, self.position, self.lock_id, self.lock_box = [], None, None, None
            self.recording, self.manual, self.stops = False, False, 0
            self.frame = None   # newest camera picture (BGR numpy array)
            self.create_subscription(PtzFrame, 'camera/ptz_frame', self.on_frame, qos_profile_sensor_data)
            self.create_subscription(String, 'detector/tracks', self.on_tracks, 5)
            self.create_subscription(Float64MultiArray, 'camera/position', self.on_position, 5)
            self.create_subscription(Float64MultiArray, 'target_coordinates', self.on_target, 5)
            self.create_subscription(Int32, 'lock/command', self.on_lock_cmd, 5)   # lock_node sends -1 when it lets go
            self.create_subscription(Bool, 'recorder/state', self.on_recording_state, 5)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.lock_pub = self.create_publisher(Int32, 'lock/command', latched)
            self.stop_pub = self.create_publisher(Empty, 'ptz/stop', 5)
            self.rec_pub = self.create_publisher(Bool, 'recorder/command', 5)
            self.sweep = None
            self.create_subscription(String, 'sweep/state', self.on_sweep_state, 5)
            self.sweep_pub = self.create_publisher(String, 'sweep/config', 5)
            self.move_pub = self.create_publisher(Float32MultiArray, 'ptz/sweep', 5)   # WASD: same path to the camera as the sweep
            self.zoom_pub = self.create_publisher(Int32, 'ptz/zoom', 5)               # Shift/Ctrl

        def on_frame(self, msg):
            img = msg.image
            self.frame = np.frombuffer(img.data, np.uint8).reshape(img.height, img.width, 3)

        def jpeg(self):
            """Newest frame with boxes drawn, as JPEG bytes. None until the first frame."""
            if self.frame is None:
                return None
            f = self.frame.copy()
            for t in self.tracks:                    # not locked targets: blue (BGR), the id only while nothing is locked
                x1, y1, x2, y2 = map(int, t['box'])
                cv2.rectangle(f, (x1, y1), (x2, y2), (255, 0, 0), 2)
                if not self.lock_box:
                    cv2.putText(f, f"{t['id']} {t['cls']} {t['conf']:.2f}", (x1, max(y1 - 8, 20)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 0, 0), 2)
            if self.lock_box:
                x1, y1, x2, y2 = map(int, self.lock_box)
                cv2.rectangle(f, (x1, y1), (x2, y2), (0, 255, 0), 4)
                cv2.putText(f, f"ID {self.lock_id}", (x1, max(y1 - 8, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)   # the id that was clicked: stays while locked
            h, w = f.shape[:2]
            f = cv2.resize(f, (VIDEO_WIDTH, h * VIDEO_WIDTH // w))
            return cv2.imencode('.jpg', f, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()

        def on_tracks(self, msg):
            self.tracks =json.loads(msg.data) ['tracks']

        def on_position(self, msg):
            pan, tilt, zoom, deg, stamp = msg.data
            self.position = {'pan': pan, 'tilt': tilt, 'zoom': zoom, 'deg': deg, 'timestamp': stamp}

        def on_lock_cmd(self, msg):
            if msg.data < 0:
                self.lock_id = self.lock_box = None

        def on_target(self, msg):
            self.lock_box = list(msg.data[:4])  if msg.data else None

        def on_recording_state(self, msg):
            self.recording = msg.data

        def on_sweep_state(self, msg):
            self.sweep = json.loads(msg.data)

        def state(self):
            pos = self.position
            if pos and time.time() - pos['timestamp'] > MAX_AGE:
                pos = None

            tracks = self.tracks
            return { 'recording': self.recording, 'sweep': self.sweep, 'file': None, 'manual': self.manual,
                    'stops': self.stops, 'mode': 'track', 'heading': pos,
                     'targets': tracks[0] if tracks else None, 'others': tracks[1:], 'threat':None,
                     'tracks': tracks,   # all boxes, so a click in the video can find the one under the mouse
                     'frame_size': [self.frame.shape[1], self.frame.shape[0]] if self.frame is not None else None,
                      'lock': { 'id': self.lock_id, 'box': self.lock_box } if self.lock_id is not None else None }


def make_app(node):
    app = Flask(__name__, static_folder=os.path.join(get_package_share_directory('code_example'), 'static'))

    @app.route('/')
    def index():
        return send_from_directory(app.static_folder, 'index.html')

    @app.route('/video.mjpg')
    def video():
        def frames():
            while True:
                jpg = node.jpeg()
                if jpg is not None:
                    yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + jpg + b'\r\n'
                time.sleep(1 / VIDEO_FPS)
        return Response(frames(), mimetype='multipart/x-mixed-replace; boundary=frame')

    @app.route('/state')
    def state():
        return jsonify(node.state())

    @app.route('/record', methods=['POST'])
    def record():
        node.rec_pub.publish(Bool(data=not node.recording))
        return jsonify(node.state())

    @app.route('/manual', methods=['POST'])
    def manual():
        node.manual = not node.manual   # manual = WASD in the page; sweep off so it does not fight the keys
        if node.manual:
            node.sweep_pub.publish(String(data=json.dumps({'enabled': False})))
        return jsonify(node.state())

    @app.route('/move/<int(signed=True):pan>/<int(signed=True):tilt>/<int(signed=True):zoom>', methods=['POST'])
    def move(pan, tilt, zoom):   # controller stops pan/tilt by itself 2 s after the last one
        node.move_pub.publish(Float32MultiArray(data=[float(pan), float(tilt)]))
        node.zoom_pub.publish(Int32(data=zoom))
        return jsonify(node.state())

    @app.route('/stop', methods=['POST'])
    def stop():
        node.stops += 1
        node.stop_pub.publish(Empty())
        return jsonify(node.state())

    @app.route('/lock/<int:track_id>', methods=['POST'])
    def lock(track_id):
        if not any(t['id'] == track_id for t in node.tracks):
            return jsonify({**node.state(), 'error': f'no track {track_id}'}), 404
        node.lock_id = track_id
        node.lock_pub.publish(Int32(data=track_id))
        return jsonify(node.state())

    @app.route('/unlock', methods=['POST'])
    def unlock():
        node.lock_id = node.lock_box = None
        node.lock_pub.publish(Int32(data=-1))
        return jsonify(node.state())

    @app.route('/sweep', methods=['POST'])
    def sweep_toggle():
        on = not (node.sweep or {}).get('enabled', True)
        node.sweep_pub.publish(String(data=json.dumps({'enabled': on})))
        return jsonify(node.state())

    @app.route('/sweep/config', methods=['POST'])
    def sweep_config():
        node.sweep_pub.publish(String(data=json.dumps(request.get_json())))
        return jsonify(node.state())


    return app

def main (args=None):
    rclpy.init(args=args)
    node = GuiNode()
    server = make_server('0.0.0.0', PORT, make_app(node), threaded=True)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    node.get_logger().info(f'GUI server running on port {PORT}')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    server.shutdown()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
