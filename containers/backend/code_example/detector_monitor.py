#!/usr/bin/env python3
"""
detector_monitor: test node for DetectorNode. Run in the same container as feed + detector.

Subscribes  camera/ptz_frame  (PtzFrame, best effort)   -> Received, bad-image check, frame buffer
            detector/tracks   (String JSON, reliable)    -> Outputted, mean/STD of time between outputs
Shows       full-resolution feed frame the detector ran on (matched by stamp) with boxes + HUD.
Keys        c = count a visual corruption, q = quit (Ctrl+C also works)
Exit        prints summary + LaTeX row; per-output CSV is written while running.

Corruptions = bad image data + unparsable tracks JSON + 'c' presses + detector-silent episodes.
Skipped     = camera frames between two consecutive detections (dropped by the detector by design).
Intervals   = arrival time at the monitor of consecutive detector/tracks messages (monotonic clock).
"""
import csv
import json
import math
import threading
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from drone_interfaces.msg import PtzFrame

STAMP_TOL = 1e-3        # s; stamps are PC wall time (~1.78e9) as float64 -> compare with tolerance
EXPECTED_MS = 40.0      # 50 fps camera, detector skips about half -> ~25 outputs/s
FONT = cv2.FONT_HERSHEY_SIMPLEX
WIN = "detector_monitor"


class Monitor(Node):
    def __init__(self):
        super().__init__("detector_monitor")
        self.declare_parameter("silent_s", 2.0)   # no tracks for this long while frames keep coming = 1 corruption
        self.declare_parameter("csv_path", time.strftime("/app/models/monitor_%Y%m%d_%H%M%S.csv"))  # /app/models is the mounted folder

        self.lock = threading.Lock()
        self.frames = deque(maxlen=40)     # (stamp, ndarray view, t_mono)  ~0.8 s at 50 fps, ~250 MB at 1080p
        self.stamps = deque(maxlen=1000)   # stamps of all valid frames, for counting skipped ones
        self.received = 0
        self.outputted = 0
        self.bad_frames = 0
        self.bad_json = 0
        self.manual = 0
        self.silent = 0
        self.skipped = 0
        self.unmatched = 0                 # tracks whose frame was already gone from the buffer
        self.n_int = 0                     # Welford running mean/variance of the intervals (ms)
        self.mean = 0.0
        self.m2 = 0.0
        self.t_last_out = None
        self.stamp_last_out = None
        self.t_last_frame = 0.0
        self.silent_flag = False
        self.arrivals = deque(maxlen=50)   # for the HUD fps
        self.show = None                   # (ndarray, tracks, t_mono) of the newest matched detection

        path = self.get_parameter("csv_path").value
        self.csv_f = open(path, "w", newline="")
        self.csv = csv.writer(self.csv_f)
        self.csv.writerow(["t_wall", "det_id", "stamp", "interval_ms", "stamp_dt_ms", "n_tracks",
                           "skipped_since_last", "latency_ms", "received", "outputted", "corruptions"])
        self.get_logger().info(f"logging to {path}")

        self.create_subscription(PtzFrame, "camera/ptz_frame", self.on_frame,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.create_subscription(String, "detector/tracks", self.on_tracks, QoSProfile(depth=20))
        self.create_timer(1.0, self.check_silence)

    def corruptions(self):   # call with lock held
        return self.bad_frames + self.bad_json + self.manual + self.silent

    # ------------------------------------------------------------------ callbacks (spin thread)
    def on_frame(self, msg):
        t = time.monotonic()
        img = msg.image
        stamp = img.header.stamp.sec + img.header.stamp.nanosec * 1e-9
        with self.lock:
            self.received += 1
            self.t_last_frame = t
            if (img.height == 0 or img.width == 0 or img.encoding != "bgr8"
                    or len(img.data) != img.height * img.width * 3):
                self.bad_frames += 1
                self.get_logger().warn(f"bad image: {img.width}x{img.height} {img.encoding} {len(img.data)} bytes")
                return
            frame = np.frombuffer(img.data, np.uint8).reshape(img.height, img.width, 3)
            self.frames.append((stamp, frame, t))
            self.stamps.append(stamp)

    def on_tracks(self, msg):
        t = time.monotonic()
        try:
            d = json.loads(msg.data)
            stamp = float(d["stamp"])
            det_id = int(d["det_id"])
            tracks = d["tracks"]
        except Exception as e:
            with self.lock:
                self.bad_json += 1
            self.get_logger().warn(f"unparsable tracks message: {e!r}")
            return
        with self.lock:
            self.outputted += 1
            self.silent_flag = False
            self.arrivals.append(t)

            interval_ms = ""
            if self.t_last_out is not None:
                x = (t - self.t_last_out) * 1000.0
                self.n_int += 1
                delta = x - self.mean
                self.mean += delta / self.n_int
                self.m2 += delta * (x - self.mean)
                interval_ms = round(x, 3)

            skipped_now = 0
            stamp_dt = ""
            if self.stamp_last_out is not None:
                lo, hi = self.stamp_last_out + STAMP_TOL, stamp - STAMP_TOL
                skipped_now = sum(1 for s in self.stamps if lo < s < hi)
                self.skipped += skipped_now
                stamp_dt = round((stamp - self.stamp_last_out) * 1000.0, 3)

            match = None
            for s, f, tm in reversed(self.frames):
                if abs(s - stamp) < STAMP_TOL:
                    match = (f, tm)
                    break
            latency = ""
            if match is None:
                self.unmatched += 1
            else:
                latency = round((t - match[1]) * 1000.0, 1)   # monitor got frame -> monitor got its tracks
                self.show = (match[0], tracks, t)

            self.t_last_out = t
            self.stamp_last_out = stamp
            self.csv.writerow([round(time.time(), 6), det_id, round(stamp, 6), interval_ms, stamp_dt, len(tracks),
                               skipped_now, latency, self.received, self.outputted, self.corruptions()])
            self.csv_f.flush()

    def check_silence(self):
        now = time.monotonic()
        limit = self.get_parameter("silent_s").value
        with self.lock:
            if (self.outputted and not self.silent_flag and now - self.t_last_frame < 1.0
                    and now - self.t_last_out > limit):
                self.silent += 1
                self.silent_flag = True
                self.get_logger().warn(f"detector silent for more than {limit} s while frames keep arriving")

    # ------------------------------------------------------------------ main thread
    def add_manual(self):
        with self.lock:
            self.manual += 1

    def render(self):
        with self.lock:
            show = self.show
            newest = self.frames[-1][1] if self.frames else None
            fps = (len(self.arrivals) - 1) / (self.arrivals[-1] - self.arrivals[0]) if len(self.arrivals) > 1 and self.arrivals[-1] > self.arrivals[0] else 0.0
            lines = [f"Received:    {self.received}", f"Outputted:   {self.outputted}",
                     f"Corruptions: {self.corruptions()}  (manual {self.manual})",
                     f"Skipped:     {self.skipped}", f"Output FPS:  {fps:.1f}"]
        banner = None
        if show is not None and time.monotonic() - show[2] < 1.0:
            img, tracks = show[0].copy(), show[1]
        elif newest is not None:
            img, tracks, banner = newest.copy(), [], "NO DETECTOR OUTPUT"
        else:
            return None
        for tr in tracks:
            x1, y1, x2, y2 = (int(v) for v in tr["box"])
            cv2.rectangle(img, (x1, y1), (x2, y2), (0, 0, 255), 3)
            cv2.putText(img, f"{tr['id']} {tr['cls']} {tr['conf']:.2f}", (x1, max(y1 - 10, 30)), FONT, 1.0, (0, 0, 255), 2)
        for i, text in enumerate(lines + ([banner] if banner else [])):
            pos = (20, 45 + 45 * i)
            cv2.putText(img, text, pos, FONT, 1.1, (0, 0, 0), 6)
            cv2.putText(img, text, pos, FONT, 1.1, (0, 255, 255) if text == banner else (255, 255, 255), 2)
        return img

    def finish(self):
        with self.lock:
            std = math.sqrt(self.m2 / (self.n_int - 1)) if self.n_int > 1 else float("nan")
            mean = self.mean if self.n_int else float("nan")
            r, o, c = self.received, self.outputted, self.corruptions()
            print("\n=== detector_monitor summary ===")
            print(f"Received frames : {r}")
            print(f"Outputted frames: {o}")
            print(f"Corruptions     : {c}  (bad image {self.bad_frames}, bad json {self.bad_json}, manual {self.manual}, detector silent {self.silent})")
            print(f"Skipped (by design, between detections): {self.skipped};  tracks without matching frame in buffer: {self.unmatched}")
            print(f"Interval between outputs: mean {mean:.2f} ms ({1000 / mean:.1f} FPS), STD {std:.2f} ms, expected {EXPECTED_MS:.0f} ms")
            print("\nLaTeX:")
            print(r"\textbf{Received Frames} & \textbf{Outputted Frames} & \textbf{Corruptions} & \textbf{STD} & \textbf{Mean} \\")
            print(f"{r} & {o} & {c} & {std:.2f} & {mean:.2f} \\\\")
            self.csv_f.close()


def main():
    rclpy.init()
    node = Monitor()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WIN, 1280, 720)
    try:
        while rclpy.ok():                      # rclpy's own SIGINT handler ends rclpy.ok(), so check it here
            img = node.render()
            if img is not None:
                cv2.imshow(WIN, img)
            k = cv2.waitKey(40) & 0xFF         # ~25 Hz display; the ROS callbacks run in the other thread
            if k == ord("q"):
                break
            if k == ord("c"):
                node.add_manual()
    except KeyboardInterrupt:
        pass
    cv2.destroyAllWindows()
    node.finish()
    rclpy.try_shutdown()
    node.destroy_node()


if __name__ == "__main__":
    main()
