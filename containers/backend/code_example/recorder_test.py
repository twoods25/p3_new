"""recorder_test: black-box test of recorder_node (T1-T9). Test and runner in one file.

Starts recorder_node itself (remapped to the *_test topics), publishes fake frames / tracks /
commands, then checks the files in RECORDINGS and the recorder/state output.

Run inside the container:   python3 recorder_test.py [video.mp4] [tracked_box21.csv]
(video and csv default to the folder this file lives in; node output goes to /tmp/recorder_node.log)

Result lines:  PASS / FAIL = real check,  INFO = known/expected behaviour, just reported.
"""
import csv
import glob
import json
import os
import signal
import subprocess
import sys
import time

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from drone_interfaces.msg import PtzFrame
from std_msgs.msg import Bool, String

HERE = os.path.dirname(os.path.abspath(__file__))
VIDEO = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, 'drone_85s_2026-10-14.mp4')
CSV = sys.argv[2] if len(sys.argv) > 2 else os.path.join(HERE, 'tracked_box21.csv')
RECORDINGS = '/app/recordings'
NODE_CMD = ['ros2', 'run', 'code_example', 'recorder_node', '--ros-args',
            '-r', 'camera/ptz_frame:=camera/ptz_frame_test',
            '-r', 'detector/tracks:=detector/tracks_test']

results = {'PASS': 0, 'FAIL': 0, 'INFO': 0}
node = None
proc = None


def report(kind, msg):
    results[kind] += 1
    print(f'[{kind}] {msg}', flush=True)


def check(cond, msg):
    report('PASS' if cond else 'FAIL', msg)


def info(msg):
    report('INFO', msg)


class Tester(Node):
    def __init__(self):
        super().__init__('recorder_test')
        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.frame_pub = self.create_publisher(PtzFrame, 'camera/ptz_frame_test', best_effort)
        self.tracks_pub = self.create_publisher(String, 'detector/tracks_test', 5)
        self.cmd_pub = self.create_publisher(Bool, 'recorder/command', 5)
        self.states = []   # (time, value) of every recorder/state message
        self.state_sub = self.create_subscription(
            Bool, 'recorder/state', lambda m: self.states.append((time.perf_counter(), m.data)), 5)

        self.cap = cv2.VideoCapture(VIDEO)
        if not self.cap.isOpened():
            raise RuntimeError(f'cannot open video {VIDEO}')
        self.rows = []
        with open(CSV) as f:
            for r in csv.DictReader(f):
                self.rows.append({'box': [float(r['x1']), float(r['y1']), float(r['x2']), float(r['y2'])],
                                  'track_id': int(r['track_id']), 'cls': r['cls'], 'conf': float(r['conf'])})
        self.box_set = {tuple(round(v, 1) for v in r['box']) for r in self.rows}
        self.tracks_on = True    # False -> publish {"tracks": []}
        self.det_id = 0
        self.row_i = 0
        self.t_track = 0.0
        self.last_start = 0.0

    # ---- spinning / waiting
    def pump(self, sec):
        end = time.perf_counter() + sec
        while time.perf_counter() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def wait_ready(self, timeout=30):
        end = time.perf_counter() + timeout
        while time.perf_counter() < end:
            self.pump(0.1)
            if (self.cmd_pub.get_subscription_count() >= 1 and self.frame_pub.get_subscription_count() >= 1
                    and self.tracks_pub.get_subscription_count() >= 1 and self.state_sub.get_publisher_count() >= 1):
                return True
        return False

    # ---- publishers
    def tick_tracks(self, now):
        """25 Hz: one track message (a CSV row, looped) or an empty one."""
        if now < self.t_track:
            return
        self.t_track = now + 0.04
        self.det_id += 1
        tracks = []
        if self.tracks_on:
            tracks = [self.rows[self.row_i % len(self.rows)]]
            self.row_i += 1
        self.tracks_pub.publish(String(data=json.dumps(
            {'det_id': self.det_id, 'stamp': time.time(), 'tracks': tracks})))

    def publish_frame(self):
        ok, f = self.cap.read()
        if not ok:   # end of video -> loop
            self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
            ok, f = self.cap.read()
            if not ok:
                raise RuntimeError('video read failed')
        msg = PtzFrame()
        t = time.time()
        sec = int(t)
        nsec = int((t - sec) * 1e9)
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = nsec
        msg.header.frame_id = 'camera'
        msg.image.header = msg.header
        msg.image.height, msg.image.width = f.shape[:2]
        msg.image.encoding = 'bgr8'
        msg.image.is_bigendian = 0
        msg.image.step = msg.image.width * 3
        msg.image.data = f.tobytes()
        msg.pan = msg.tilt = msg.zoom = 0.0
        msg.pan_tilt_moving = msg.zoom_moving = msg.pose_held = False
        self.frame_pub.publish(msg)
        return round(sec + nsec * 1e-9, 3)   # same formula as the recorder's log

    def send_frames(self, n, fps):
        """n frames at fps (video loops), tracks at 25 Hz alongside. Returns (stamps, achieved fps)."""
        stamps = []
        period = 1.0 / fps
        t0 = t_next = time.perf_counter()
        for _ in range(n):
            while True:
                now = time.perf_counter()
                self.tick_tracks(now)
                rclpy.spin_once(self, timeout_sec=0)
                if now >= t_next:
                    break
                time.sleep(0.001)
            t_next += period
            stamps.append(self.publish_frame())
        return stamps, n / (time.perf_counter() - t0)

    def command(self, value, wait=0.5):
        self.cmd_pub.publish(Bool(data=value))
        self.pump(wait)

    def start(self):
        """Start command; waits so two recordings never get the same (1 s resolution) filename."""
        while time.perf_counter() - self.last_start < 1.1:
            self.pump(0.05)
        self.command(True)
        self.last_start = time.perf_counter()


# ---- file helpers
def snapshot():
    return set(glob.glob(os.path.join(RECORDINGS, '*')))


def new_bases(before):
    return sorted({os.path.splitext(p)[0] for p in snapshot() - before})


def read_log(base):
    rows, bad = [], 0
    if not os.path.exists(base + '.json'):
        return rows, bad
    with open(base + '.json') as f:
        for line in f:
            try:
                rows.append(json.loads(line))
            except ValueError:
                bad += 1
    return rows, bad


def mp4_info(base):
    path = base + '.mp4'
    if not os.path.exists(path):
        return None
    cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        return {'opened': False, 'size': os.path.getsize(path)}
    n = 0
    while cap.read()[0]:
        n += 1
    return {'opened': True, 'frames': n, 'fps': cap.get(cv2.CAP_PROP_FPS),
            'w': int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), 'h': int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))}


def check_recording(label, base, sent):
    """Common checks for one finished recording. Returns (rows, mp4 info)."""
    rows, bad = read_log(base)
    n, s = len(rows), len(sent)
    if n == s:
        check(True, f'{label}: log has all {s} rows')
    elif n < s:
        info(f'{label}: {s - n} of {s} frames not in the log (BEST_EFFORT drop / node too slow)')
    else:
        check(False, f'{label}: log has MORE rows ({n}) than frames sent ({s})')
    check(bad == 0, f'{label}: every json line is valid')
    check([r['frame'] for r in rows] == list(range(1, n + 1)), f'{label}: frame numbers run 1..{n}')
    stamps = [r['frame_stamp'] for r in rows]
    check(set(stamps) <= set(sent), f'{label}: logged frame_stamps are the ones we sent')
    check(stamps == sorted(stamps), f'{label}: frame_stamps increasing')
    mp = mp4_info(base)
    check(mp is not None and mp['opened'], f'{label}: mp4 exists and is playable')
    if mp and mp['opened']:
        check(mp['frames'] == n, f'{label}: mp4 has {mp["frames"]} frames, log has {n}')
    return rows, mp


def run_tests():
    check(node.wait_ready(), 'node discovered (all 4 topics connected)')
    node.pump(1.5)

    # ---------------- T2: frames before any start
    before = snapshot()
    node.states.clear()
    node.send_frames(30, 50)
    node.pump(1.5)
    check(not new_bases(before), 'T2: frames before start -> no files created')
    check(len(node.states) >= 1 and not any(v for _, v in node.states), 'T2: state stays False')

    # ---------------- T7: stop while not recording
    node.states.clear()
    node.command(False)
    check(node.states and node.states[-1][1] is False, 'T7: stop while idle -> state False')
    check(not new_bases(before), 'T7: stop while idle -> no files created')
    check(proc.poll() is None, 'T7: node still alive')

    # ---------------- T5: state output (empty recording, no frames)
    before = snapshot()
    node.states.clear()
    node.start()
    check(node.states and node.states[-1][1] is True, 'T5: state True right after start command')
    node.states.clear()
    node.pump(2.5)
    check(len(node.states) >= 2 and all(v for _, v in node.states),
          f'T5: heartbeat while recording: {len(node.states)} msgs in 2.5 s, all True')
    node.states.clear()
    node.command(False, 0.2)
    node.pump(2.5)
    check(node.states and node.states[0][1] is False, 'T5: state False right after stop command')
    check(len(node.states) >= 2 and not any(v for _, v in node.states),
          f'T5: heartbeat while idle: {len(node.states)} msgs in 2.7 s, all False')
    bases = new_bases(before)
    if len(bases) == 1 and not os.path.exists(bases[0] + '.mp4') and os.path.getsize(bases[0] + '.json') == 0:
        info('T5: recording with 0 frames -> empty .json, no .mp4 (expected)')
    else:
        check(False, f'T5: unexpected files for 0-frame recording: {bases}')

    # ---------------- T1 + T4: 100 frames @25 FPS, 50 with tracks then 50 without
    before = snapshot()
    node.start()
    node.tracks_on = True
    stamps_a, fps_a = node.send_frames(50, 25)
    node.tracks_on = False
    stamps_b, fps_b = node.send_frames(50, 25)
    node.pump(0.5)
    node.command(False)
    sent = stamps_a + stamps_b
    info(f'T1: achieved send rate {fps_a:.1f} / {fps_b:.1f} fps (target 25)')
    bases = new_bases(before)
    check(len(bases) == 1, 'T1: exactly one recording created')
    t1_base = bases[0] if bases else None
    if t1_base:
        rows, mp = check_recording('T1', t1_base, sent)
        if mp and mp['opened']:
            frame = node.cap.get(cv2.CAP_PROP_FRAME_WIDTH), node.cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
            check((mp['w'], mp['h']) == (int(frame[0]), int(frame[1])), f'T1: mp4 size {mp["w"]}x{mp["h"]} = video size')
            info(f'T1: mp4 header says {mp["fps"]:.0f} fps (FPS constant) but frames came at 25 fps '
                 f'-> plays {len(rows) / 25:.1f} s of footage in {len(rows) / mp["fps"]:.1f} s (expected)')
        # T4
        set_a, set_b = set(stamps_a), set(stamps_b)
        part_a = [r for r in rows if r['frame_stamp'] in set_a][3:]   # skip 3 rows of switch-over lag
        part_b = [r for r in rows if r['frame_stamp'] in set_b][3:]
        check(len(part_a) > 0 and all(r['box'] is not None and tuple(r['box']) in node.box_set for r in part_a),
              f'T4: with tracks -> box is a CSV box ({len(part_a)} rows)')
        check(all(r['det_id'] > 0 and r['det_stamp'] > 0 for r in part_a), 'T4: with tracks -> det_id and det_stamp set')
        check(len(part_b) > 0 and all(r['box'] is None for r in part_b),
              f'T4: without tracks -> box is null ({len(part_b)} rows)')
        check(all(r['det_id'] > 0 for r in part_b), 'T4: without tracks -> det_id still follows the (empty) messages')
        check(all(r['target'] == [] for r in rows), 'T4: target is [] in every row')

    # ---------------- T3: frames after stop
    if t1_base:
        before = snapshot()
        n_before = len(read_log(t1_base)[0])
        node.send_frames(30, 50)
        node.pump(0.5)
        check(len(read_log(t1_base)[0]) == n_before, 'T3: frames after stop -> old log not touched')
        check(not new_bases(before), 'T3: frames after stop -> no new files')

    # ---------------- T6: start while already recording (>1 s apart)
    before = snapshot()
    node.tracks_on = True
    node.start()
    sent1, _ = node.send_frames(20, 50)
    node.pump(0.5)
    node.pump(1.2)
    node.start()   # second start, recording 1 is still open
    sent2, _ = node.send_frames(20, 50)
    node.pump(0.5)
    node.command(False)
    bases = new_bases(before)
    check(len(bases) == 2, f'T6: two start commands 1.2 s apart -> {len(bases)} recordings')
    if len(bases) == 2:
        check_recording('T6 first', bases[0], sent1)       # closed cleanly by the second start
        check_recording('T6 second', bases[1], sent2)
        rows2, _ = read_log(bases[1])
        check(rows2 and rows2[0]['frame'] == 1, 'T6: frame counter restarts at 1')

    # T6b: two starts in the same second (filename collision)
    before = snapshot()
    node.start()
    node.command(True, 0.1)
    node.send_frames(10, 50)
    node.pump(0.5)
    node.command(False)
    n_files = len(new_bases(before))
    if n_files == 1:
        info('T6b: two starts in the same second -> ONE file: the first recording was overwritten (known issue)')
    else:
        info(f'T6b: two starts straddled a second boundary -> {n_files} files (re-run to see the collision)')

    # ---------------- T8: 100 frames @50 FPS
    before = snapshot()
    node.start()
    sent, achieved = node.send_frames(100, 50)
    node.pump(0.5)
    node.command(False)
    info(f'T8: achieved send rate {achieved:.1f} fps (target 50)')
    bases = new_bases(before)
    check(len(bases) == 1, 'T8: exactly one recording created')
    if bases:
        check_recording('T8', bases[0], sent)

    # ---------------- T9: node killed mid-recording
    before = snapshot()
    node.start()
    sent, _ = node.send_frames(120, 50)
    node.pump(0.3)
    os.killpg(proc.pid, signal.SIGKILL)
    proc.wait()
    node.pump(0.2)
    check(proc.poll() is not None, 'T9: node killed with SIGKILL while recording')
    bases = new_bases(before)
    check(len(bases) == 1, 'T9: recording files exist after the kill')
    if bases:
        rows, bad = read_log(bases[0])
        check(len(rows) >= 1, f'T9: log survived the kill ({len(rows)} of {len(sent)} rows)')
        info(f'T9: {len(sent) - len(rows)} rows lost (log is flushed every 50 frames, up to 49 can be lost)')
        if bad:
            info(f'T9: {bad} truncated line(s) at the end of the json')
        mp = mp4_info(bases[0])
        if mp is None:
            info('T9: no .mp4 file at all')
        elif not mp['opened']:
            info(f'T9: mp4 is UNPLAYABLE after kill ({mp["size"]} bytes, writer never released) - expected')
        else:
            info(f'T9: mp4 still opens, {mp["frames"]} frames readable')
    node.states.clear()
    node.pump(2.0)
    check(not node.states, 'T9: no recorder/state messages after the kill')


def stop_proc():
    if proc is not None and proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(5)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)


def main():
    global node, proc
    rclpy.init()
    node = Tester()
    log = open('/tmp/recorder_node.log', 'w')
    proc = subprocess.Popen(NODE_CMD, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        run_tests()
    finally:
        stop_proc()
        node.destroy_node()
        rclpy.try_shutdown()
    print(f'\nDONE: {results["PASS"]} PASS, {results["FAIL"]} FAIL, {results["INFO"]} INFO '
          f'(recordings left in {RECORDINGS}, node log in /tmp/recorder_node.log)')
    sys.exit(1 if results['FAIL'] else 0)


if __name__ == '__main__':
    main()