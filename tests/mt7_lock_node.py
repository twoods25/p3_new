"""MT-7 lock module test: lock_node with made-up frames and tracks, no camera and no YOLO.

A simulated drone moves in pan/tilt degrees as a function of time. The script plays the camera
(PtzFrame with a pose) and the detector (detector/tracks with the same stamp), and compares what
lock_node publishes on target_coordinates with where the drone really was at that frame's stamp.
Run inside the stack image: tests/run_module_test.sh mt7_lock_node.py
"""
import json
import math
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float64MultiArray, Int32, String

from drone_interfaces.msg import PtzFrame
from code_example.kalmanClass import hfov

W, H, FPS = 1920, 1080, 25
ZOOM = 1.0                       # max zoom: 2.2 deg wide
PPD = W / hfov(ZOOM)             # px per degree, ~873
BOX = 30                         # px, drone held at 30 px (F4)
QUAD = 'quadcopter'


class Rig(Node):
    """Plays the camera and the detector; records what lock_node publishes."""

    def __init__(self):
        super().__init__('mt7_rig')
        self.img_pub = self.create_publisher(PtzFrame, 'camera/ptz_frame', qos_profile_sensor_data)
        self.trk_pub = self.create_publisher(String, 'detector/tracks', 5)
        self.cmd_pub = self.create_publisher(Int32, 'lock/command', 5)
        self.create_subscription(Float64MultiArray, 'target_coordinates', self.on_target, 100)
        self.create_subscription(Int32, 'lock/command', self.on_cmd, 5)
        self.frame = np.zeros((H, W, 3), np.uint8).tobytes()
        self.det_id, self.views = 0, {}
        self.reset()

    def reset(self):
        self.targets, self.released, self.t0 = [], None, time.time()

    def on_target(self, m):
        self.targets.append((time.time(), list(m.data)))

    def on_cmd(self, m):
        if m.data < 0:
            self.released = time.time()

    def spin(self, s):
        end = time.time() + s
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.005)

    def run(self, seconds, scene):
        """Play frames for `seconds`. scene(t, truth=False) -> (pan, tilt, [(id, cls, drone_pan, drone_tilt)]),
        t = seconds since reset(); truth=True gives the real drone first, also while it is hidden.
        Returns the frame stamps that were sent."""
        stamps, end = [], time.time() + seconds
        while time.time() < end:
            stamp = time.time()
            pan, tilt, tracks = scene(stamp - self.t0)
            self.views[round(stamp, 6)] = (pan, tilt, scene, self.t0)
            msg = PtzFrame()
            msg.header.stamp.sec, msg.header.stamp.nanosec = int(stamp), int((stamp % 1) * 1e9)
            msg.image.height, msg.image.width, msg.image.encoding, msg.image.step = H, W, 'bgr8', W * 3
            msg.image.data = self.frame
            msg.pan, msg.tilt, msg.zoom = float(pan), float(tilt), ZOOM
            self.img_pub.publish(msg)
            self.spin(0.01)                   # frame first, so lock_node has it when the tracks come
            out = []
            for i, cls, dp, dt in tracks:
                cx, cy = W / 2 + (dp - pan) * PPD, H / 2 - (dt - tilt) * PPD
                out.append({'id': i, 'cls': cls, 'conf': 0.9, 'width': BOX,
                            'box': [cx - BOX / 2, cy - BOX / 2, cx + BOX / 2, cy + BOX / 2]})
            self.det_id += 1
            self.trk_pub.publish(String(data=json.dumps({'det_id': self.det_id, 'stamp': stamp, 'tracks': out})))
            stamps.append(stamp)
            self.spin(max(0.0, stamp + 1 / FPS - time.time()))
        return stamps

    def lock(self, track_id):
        self.cmd_pub.publish(Int32(data=track_id))
        self.spin(0.1)

    def unlock(self):
        self.cmd_pub.publish(Int32(data=-1))
        self.spin(0.3)
        self.reset()

    def published(self, since):
        """Non-empty boxes published for frames stamped after `since`: [(stamp, box)]."""
        return [(d[5], d[:4]) for _, d in self.targets if d and d[5] > since]

    def error(self, stamp, box):
        """Pixel distance between a published box and where the real drone was in that frame."""
        pan, tilt, scene, t0 = self.views[round(stamp, 6)]
        _, _, tracks = scene(stamp - t0, truth=True)
        _, _, dp, dt = tracks[0]
        cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
        return math.hypot(cx - (W / 2 + (dp - pan) * PPD), cy - (H / 2 - (dt - tilt) * PPD))


def main():
    rclpy.init()
    node = subprocess.Popen([sys.executable, '-m', 'code_example.lock_node'])
    rig = Rig()
    rig.spin(3.0)                              # discovery
    results = []

    def case(name, desc, ok, result):
        results.append((name, desc, result, bool(ok)))
        print(f'{name} {"PASS" if ok else "FAIL"}  {desc}: {result}', flush=True)

    def lock_on(scene):
        rig.reset()
        rig.run(0.2, scene)                    # tracks before the click, as in the GUI
        rig.lock(1)

    # T1 same id every frame, drone at 0.2 deg/s: the box follows the drone
    def s1(t, truth=False):
        return 0.0, 0.0, [(1, QUAD, 0.2 * t, 0.0)]
    lock_on(s1)
    rig.run(2.0, s1)
    errs = [rig.error(s, b) for s, b in rig.published(rig.t0 + 1.3)]
    case('T1', 'Same id every frame, drone at 0.2 deg/s', errs and max(errs) < 10,
         f'max error in the last 1 s: {max(errs):.1f} px')
    rig.unlock()

    # T2 N4: the drone jumps 60 px in one frame and the tracker gives it a new id
    j = 60 / PPD
    def s2(t, truth=False):
        return 0.0, 0.0, [(1, QUAD, 0.0, 0.0)] if t < 1.2 else [(2, QUAD, j, 0.0)]
    lock_on(s2)
    rig.run(1.6, s2)
    errs = [rig.error(s, b) for s, b in rig.published(rig.t0 + 1.2)]
    case('T2', 'Jump of 60 px with a new id (N4)', errs and errs[-1] < 10,
         f'{len(errs)} frames after the jump, error at the end {errs[-1]:.1f} px')
    rig.unlock()

    # T3 the same jump, with another drone 0.7 deg away in the same frames
    def s3(t, truth=False):
        return 0.0, 0.0, s2(t)[2] + ([(3, QUAD, 0.5, 0.5)] if t >= 1.2 else [])
    lock_on(s3)
    rig.run(1.6, s3)
    errs = [rig.error(s, b) for s, b in rig.published(rig.t0 + 1.2)]
    case('T3', 'Jump of 60 px, other drone 0.7 deg away', errs and errs[-1] < 10,
         f'error to the real drone at the end {errs[-1]:.1f} px')
    rig.unlock()

    # T4 drone hidden after 1 s, a bird 20 px away: never switches class
    def s4(t, truth=False):
        me = [(1, QUAD, 0.0, 0.0)]
        return 0.0, 0.0, me if truth or t <= 1.0 else [(4, 'bird', 20 / PPD, 0.0)]
    lock_on(s4)
    rig.run(2.5, s4)
    on_bird = [b for s, b in rig.published(rig.t0 + 1.0) if abs((b[0] + b[2]) / 2 - (W / 2 + 20)) < 3]
    case('T4', 'Drone hidden, bird 20 px away', not on_bird, f'{len(on_bird)} frames on the bird')
    rig.unlock()

    # T5 drone hidden after 1 s, another drone 1 deg away (870 px, inside the image): refused
    def s5(t, truth=False):
        return 0.0, 0.0, [(1, QUAD, 0.0, 0.0)] if truth or t <= 1.0 else [(5, QUAD, 1.0, 0.0)]
    lock_on(s5)
    rig.run(2.5, s5)
    on_far = [b for s, b in rig.published(rig.t0 + 1.0) if abs((b[0] + b[2]) / 2 - (W / 2 + PPD)) < 50]
    case('T5', 'Drone hidden, other drone 1 deg away', not on_far, f'{len(on_far)} frames on the other drone')
    rig.unlock()

    # T6 drone still, camera pans 0.5 deg/s, drone hidden the last 1 s: the prediction stays on it
    def s6(t, truth=False):
        return 0.5 * t, 0.0, [(1, QUAD, 0.0, 0.0)] if truth or t < 2.0 else []
    lock_on(s6)
    rig.run(3.0, s6)
    errs = [rig.error(s, b) for s, b in rig.published(rig.t0 + 2.0)]
    case('T6', 'Camera pans 0.5 deg/s, drone still, hidden 1 s', errs and max(errs) < 10,
         f'{len(errs)} predictions, max error {max(errs):.1f} px')
    rig.unlock()

    # T7 drone at 0.3 deg/s hidden for 1.9 s: a prediction for every frame, close to the drone
    def s7(t, truth=False):
        return 0.0, 0.0, [(1, QUAD, 0.3 * t, 0.0)] if truth or t < 2.2 else []
    lock_on(s7)
    rig.run(2.0, s7)
    sent = rig.run(2.1, s7)
    last = max(s for s in rig.views if s < rig.t0 + 2.2)         # last frame with the drone
    sent = [s for s in sent if s - rig.t0 >= 2.2 and s - last < 1.9]
    rig.spin(0.2)
    want = {round(x, 6) for x in sent}
    got = [g for g in rig.published(rig.t0) if round(g[0], 6) in want]
    errs = [rig.error(s, b) for s, b in got] or [float('inf')]
    case('T7', 'Drone at 0.3 deg/s hidden 1.9 s', len(got) == len(sent) and max(errs) < 30,
         f'{len(got)}/{len(sent)} frames with a prediction, max error {max(errs):.1f} px')
    rig.unlock()

    # T8 F6: hidden 3.0 s, back with a new id near its path: found again <= 3.24 s after the last
    #    detection (0.1 deg/s, so the drone stays inside the 2.2 deg image while the camera stands still)
    def s8(t, truth=False):
        if not truth and 2.0 <= t < 5.0:
            return 0.0, 0.0, []
        return 0.0, 0.0, [(1 if t < 2.0 else 7, QUAD, 0.1 * t, 0.0)]
    lock_on(s8)
    rig.run(5.5, s8)
    last = max(s for s in rig.views if s < rig.t0 + 2.0)   # stamp of the last frame with the drone
    back = [s for s, _ in rig.published(rig.t0 + 5.0)]
    found = back[0] - last if back else None
    case('T8', 'Hidden 3.0 s, back with a new id (F6)', found is not None and found <= 3.24,
         f'found again {found:.2f} s after the last detection' if found else 'not found')
    rig.unlock()

    # T9 gone for good: [] after 2 s (search), released after 10 s
    def s9(t, truth=False):
        return 0.0, 0.0, [(1, QUAD, 0.0, 0.0)] if truth or t < 0.7 else []
    lock_on(s9)
    rig.run(0.5, s9)
    t_last = rig.t0 + 0.7
    empty = None
    while time.time() - t_last < 11.5 and rig.released is None:
        rig.run(0.1, s9)
        if empty is None:
            e = [t for t, d in rig.targets if not d]
            empty = e[0] - t_last if e else None
    rel = rig.released - t_last if rig.released else None
    case('T9', 'Gone for good: search, then release',
         empty is not None and 1.9 <= empty <= 2.3 and rel is not None and 9.9 <= rel <= 10.5,
         f'search after {empty:.2f} s, released after {rel:.2f} s' if empty and rel else f'search {empty}, release {rel}')

    node.terminate()
    passed = sum(r[3] for r in results)
    print(f'\nMT-7: {passed}/{len(results)} passed', flush=True)
    json.dump(results, open('/results/mt7.json', 'w'), indent=1)
    rig.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
