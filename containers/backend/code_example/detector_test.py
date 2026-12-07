"""feed_test: plays a video at 50 FPS as PtzFrame on /camera/ptz_frame_test
and logs detector/tracks to CSV.

  python3 feed_test.py --video drone.mp4 --label T1

Writes  <label>_sent.csv, <label>_frames.csv, <label>_tracks.csv
"""
import argparse, csv, json, math, queue, threading, time
import cv2, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from drone_interfaces.msg import PtzFrame

ap = argparse.ArgumentParser()
ap.add_argument('--video', required=True)
ap.add_argument('--label', default='T1')
ap.add_argument('--fps', type=float, default=50.0)
ap.add_argument('--topic', default='/camera/ptz_frame_test')
args = ap.parse_args()


def stamp_key(s):                         # same formula as detector_node
    return s.sec + s.nanosec * 1e-9


class FeedTest(Node):
    def __init__(self):
        super().__init__('feed_test')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(PtzFrame, args.topic, qos)
        self.create_subscription(String, 'detector/tracks', self.on_tracks, 1000)
        self.sent = []          # (frame_idx, stamp, send_time)
        self.idx_of = {}        # stamp -> frame_idx
        self.frames = []        # one row per detector output
        self.tracks = []        # one row per track
        self.last_out = time.time()
        self.t_prev = None
        self.done = False

    def on_tracks(self, msg):
        arr = self.get_clock().now().nanoseconds * 1e-9
        d = json.loads(msg.data)
        st = d['stamp']
        idx = self.idx_of.get(st, -1)
        gap = '' if self.t_prev is None else round((arr - self.t_prev) * 1000, 2)
        self.t_prev = arr
        self.last_out = time.time()
        self.frames.append([d['det_id'], idx, repr(st), repr(arr),
                            round((arr - st) * 1000, 2), gap,
                            d.get('proc_ms', ''), len(d['tracks']),
                            json.dumps(d['tracks'])])
        for t in d['tracks']:
            x1, y1, x2, y2 = t['box']
            self.tracks.append([d['det_id'], idx, repr(st), t['id'], t['cls'],
                                t['conf'], t['width'],
                                round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)])

    def feed(self):
        cap = cv2.VideoCapture(args.video)
        src_fps = cap.get(cv2.CAP_PROP_FPS) or args.fps
        n_src = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
        n_out = int(n_src * args.fps / src_fps)
        print(f'video {src_fps:.1f} fps, {n_src} frames -> {n_out} frames at {args.fps} fps')

        # reader thread: decodes ahead so decoding never delays the 50 Hz publish
        q = queue.Queue(maxsize=100)

        def reader():
            cur, cur_i = None, -1
            for i in range(n_out):
                want = int(i * src_fps / args.fps)
                while cur_i < want:
                    ok, f = cap.read()
                    if not ok:
                        q.put(None); return
                    cur, cur_i = f, cur_i + 1
                if cur.shape[:2] != (1080, 1920):
                    cur = cv2.resize(cur, (1920, 1080))
                q.put(cur)
            q.put(None)
        threading.Thread(target=reader, daemon=True).start()

        while self.pub.get_subscription_count() == 0:
            time.sleep(0.1)
        #q.queue[0] if False else None
        while q.qsize() < 50 and q.qsize() < n_out:   # prefill
            time.sleep(0.05)

        period = 1 / args.fps
        t0 = time.perf_counter()
        i = 0
        while True:
            frame = q.get()
            if frame is None:
                break
            while time.perf_counter() < t0 + i * period:
                time.sleep(0.0003)
            m = PtzFrame()
            now = self.get_clock().now()
            m.header.stamp = now.to_msg()
            m.header.frame_id = 'camera'
            m.image.header.stamp = m.header.stamp
            m.image.header.frame_id = 'camera'
            m.image.height, m.image.width = 1080, 1920
            m.image.encoding, m.image.step = 'bgr8', 1920 * 3
            m.image.data = frame.tobytes()
            m.pan, m.tilt, m.zoom = 0.0, 0.0, 0.0001
            m.pan_tilt_moving, m.zoom_moving, m.pose_held = False, False, True
            st = stamp_key(m.header.stamp)
            self.idx_of[st] = i
            self.pub.publish(m)
            self.sent.append([i, repr(st), repr(now.nanoseconds * 1e-9)])
            i += 1
        print(f'sent {i} frames')
        # wait until the detector has been quiet for 3 s (max 30 s)
        t_end = time.time()
        while time.time() - self.last_out < 3 and time.time() - t_end < 30:
            time.sleep(0.2)
        self.done = True
        rclpy.shutdown()


rclpy.init()
node = FeedTest()
threading.Thread(target=node.feed, daemon=True).start()
try:
    rclpy.spin(node)
except Exception:
    pass

L = args.label
with open(f'{L}_sent.csv', 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['frame_idx', 'stamp', 'send_time'])
    w.writerows(node.sent)
with open(f'{L}_frames.csv', 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['det_id', 'frame_idx', 'stamp', 'arrival_time', 'latency_ms',
                'interval_ms', 'proc_ms', 'n_tracks', 'tracks_json'])
    w.writerows(node.frames)
with open(f'{L}_tracks.csv', 'w', newline='') as f:
    w = csv.writer(f)
    w.writerow(['det_id', 'frame_idx', 'stamp', 'track_id', 'cls', 'conf',
                'width', 'x1', 'y1', 'x2', 'y2'])
    w.writerows(node.tracks)
print(f'sent {len(node.sent)}, detector outputs {len(node.frames)}, '
      f'track rows {len(node.tracks)}')