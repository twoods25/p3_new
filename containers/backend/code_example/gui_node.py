"""gui_node: the web panel (same page and /state as GUIServer, guiClass.py), on port 8080.

Subscribes  detector/tracks, camera/position, target_coordinates, recorder/state
Publishes   lock/command (Int32, -1 = release), ptz/stop (Empty), recorder/command (Bool)
"""

import json
import os
import threading
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from flask import Flask, jsonify, send_from_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, Empty, Float64MultiArray, Int32, String
from werkzeug.serving import make_server


port = 8080
max_age = 3.0  # s; older than this, the GUI will show "no data" for the camera position and target coordinates




class GuiNode(Node):
        def __init__(self):
            super().__init__('gui_node')
            self.tracks, self.position, self.lock_id, self.lock_box = [], None, None, None
            self.recording, self.manual, self.stops = False, False, 0
            self.create_subscription(String, 'detector/tracks', self.tracks_callback, 5)
            self.create_subscription(Float64MultiArray, 'camera/position', self.position_callback, 5)
            self.create_subscription(Float64MultiArray, 'target_coordinates', self.target_callback, 5)
            self.create_subscription(Bool, 'recorder/state', self.on_rec, 5)
            latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.lock_pub = self.create_publisher(Int32, 'lock/command', latched)
            self.stop_pub = self.create_publisher(Empty, 'ptz/stop', 5)
            self.rec_pub = self.create_publisher(Bool, 'recorder/command', 5)

        def on_tracks(msg):
            self.tracks =json.loads(msg.data) ['tracks']

        def on_position(msg):
            pan, tilt, zoom, deg, stamp = msg.data
            self.position = {'pan': pan, 'tilt': tilt, 'zoom': zoom, 'deg': deg, 'timestamp': stamp}

        def on_target(self, msg):
            self.lock_box = list(msg.data[:4])  """x1, y1, x2, y2"""  if msg.data else None

        def on_rec(self, msg):
            self.recording = msg.data

        def state(self):
            pos = self.position
            if pos and time.time() - pos['timestamp'] > MAX_AGE:
                pos = None

            tracks = self.tracks
            return { 'recording': self.recording, 'file': None, 'manuever': self.manual,
                    'stops': self.stops, 'mode': 'track', 'heading': pos,
                     'targets': tracks[1] if tracks else None, others: tracks[1], 'threat':None,
                      'lock': { 'id': self.lock_id, 'box': self.lock_box } if self.lock_id is not None else None }

def on_tracks(self, msg):
        self.tracks = json.loads(msg.data)['tracks']

def on_position(self, msg):
        pan, tilt, zoom, deg, stamp = msg.data
        self.position = {'pan': pan, 'tilt': tilt, 'zoom': zoom, 'deg': deg, 'timestamp': stamp}

def on_target(self, msg):
        self.lock_box = list(msg.data[:4])  """x1, y1, x2, y2"""  if msg.data else None

def on_rec(self, msg):
        self.recording = msg.data

def state(self):
        pos = self.position
        if pos and time.time() - pos['timestamp'] > max_age:
            pos = None

        tracks = self.tracks
        return { 'recording': self.recording, 'file': None, 'manuever': self.manual,
                'stops': self.stops, 'mode': 'track', 'heading': pos,
                 'targets': tracks[1] if tracks else None, others: tracks[1], 'threat':None,
                  'lock': { 'id': self.lock_id, 'box': self.lock_box } if self.lock_id is not None else None }


def make_app(node):
    app = Flask(__name__, static_folder=os.path.join(get_package_share_directory('code_example'), 'web'))
    app.config['JSONIFY_PRETTYPRINT_REGULAR'] = True

    @app.route('/')
    def index():
        return send_from_directory(app.static_folder, 'index.html')

    @app.route('/state')
    def state():
        return jsonify(node.state())

    @app.route('/record', methods=['POST'])
    def record():
        return jsonify({'status': 'success'})

    return app
