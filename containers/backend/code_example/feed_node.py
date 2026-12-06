#!/usr/bin/env python3
"""
Axis Q6225-LE feed node: one RTSP session (video + ONVIF PTZ metadata) -> one PtzFrame per decoded frame.

Sync idea (brute force): camera timestamps are ignored. Every packet is stamped with the PC clock the
moment it comes out of the demuxer. Video lags the metadata by ~0.2 s, so when a frame arrives, the pose
samples around (arrival - video_delay) are already in the buffer: we interpolate there and publish at once.
"""
import threading
import time
from collections import deque

import av
import rclpy
from lxml import etree
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from drone_interfaces.msg import PtzFrame

# ADJUST: whatever credentials.py exposes. Used only when the rtsp_url parameter is empty.
# Use the same URL that worked in probe_rtsp_metadata.py (it must produce the video + data streams).
from code_example import credentials #may be changed to : from . import credentials

NS = {"tt": "http://www.onvif.org/ver10/schema"}
HISTORY = 200      # samples kept per channel (~6 s at 30 Hz); trimmed by count so the last sample survives long stillness
MAX_GAP = 0.25     # s; if the two bracketing samples are further apart than this, the camera was still -> hold, don't ramp
NAN = float("nan")


def interp(buf, T):
    """buf: deque of (t, v1, v2, ...) ascending in t. Returns (values or None, held)."""
    if not buf:
        return None, True
    if T >= buf[-1][0]:              # newer than everything we have: hold last value
        return buf[-1][1:], True
    if T <= buf[0][0]:               # older than everything we have: hold oldest
        return buf[0][1:], True
    i = len(buf) - 1                 # find the bracketing pair, scanning from the newest end
    while buf[i - 1][0] > T:
        i -= 1
    a, b = buf[i - 1], buf[i]
    if b[0] - a[0] > MAX_GAP:        # gap in metadata = camera was still until b; value at T is a's
        return a[1:], True
    w = (T - a[0]) / (b[0] - a[0])
    return tuple(x + (y - x) * w for x, y in zip(a[1:], b[1:])), False


class FeedNode(Node):
    def __init__(self):
        super().__init__("feed_node")
        self.declare_parameter("rtsp_url", "")
        self.declare_parameter("video_delay", 0.2)   # seconds, tunable live: ros2 param set /feed_node video_delay 0.25

        # best effort + depth 1: a slow subscriber can never stall the demux loop.
        # Subscribers must use best effort too (e.g. qos_profile_sensor_data).
        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.pub = self.create_publisher(PtzFrame, "/camera/ptz_frame", qos)

        self.pt_buf = deque(maxlen=HISTORY)   # (t, pan, tilt)
        self.zm_buf = deque(maxlen=HISTORY)   # (t, zoom)
        self.pt_moving = False
        self.zm_moving = False
        self.n_frames = 0
        self.n_held = 0
        self.t_log = time.monotonic()

    # ---------------------------------------------------------------- stream loop (runs in a thread)
    def run(self):
        while rclpy.ok():
            try:
                self.stream_once()
            except Exception as e:
                self.get_logger().error(f"stream error: {e!r}; reconnecting in 2 s")
            time.sleep(2.0)

    def stream_once(self):
        url = self.get_parameter("rtsp_url").value or credentials.RTSP_URL   # ADJUST if credentials.py differs
        self.pt_buf.clear()
        self.zm_buf.clear()

        container = av.open(url, options={"rtsp_transport": "tcp"}, timeout=10.0)
        video = container.streams.video[0]
        video.thread_type = "SLICE"   # frame threading would add decoder latency and make the delay less constant
        data = [s for s in container.streams if s.type == "data"]
        if not data:
            raise RuntimeError("no data (metadata) stream in the RTSP session; check the URL")
        self.get_logger().info(f"connected: video {video.codec_context.width}x{video.codec_context.height}, data stream index {data[0].index}")

        for packet in container.demux(video, data[0]):
            t_mono = time.monotonic()    # arrival stamps, taken before any decoding/parsing
            t_wall = time.time_ns()
            if packet.size == 0:         # flush packet at end of stream
                continue
            if packet.stream.type == "data":
                self.handle_data(bytes(packet), t_mono)
            else:
                for frame in packet.decode():
                    self.handle_frame(frame, t_mono, t_wall)
            if not rclpy.ok():
                break
        container.close()

    # ---------------------------------------------------------------- metadata
    def handle_data(self, raw, t):
        try:
            root = etree.fromstring(raw)
        except Exception as e:
            self.get_logger().warning(f"unparsable metadata doc: {e!r}", throttle_duration_sec=5.0)
            return
        pt = root.find(".//tt:Position/tt:PanTilt", NS)
        zm = root.find(".//tt:Position/tt:Zoom", NS)
        ms_pt = root.find(".//tt:MoveStatus/tt:PanTilt", NS)
        ms_zm = root.find(".//tt:MoveStatus/tt:Zoom", NS)
        if pt is not None:
            self.pt_buf.append((t, float(pt.get("x")), float(pt.get("y"))))   # degrees, raw
        if zm is not None:
            self.zm_buf.append((t, float(zm.get("x"))))                        # 0-1, raw
        if ms_pt is not None:
            self.pt_moving = (ms_pt.text.strip() == "MOVING")
        if ms_zm is not None:
            self.zm_moving = (ms_zm.text.strip() == "MOVING")

    # ---------------------------------------------------------------- video
    def handle_frame(self, frame, t_mono, t_wall):
        delay = self.get_parameter("video_delay").value
        T = t_mono - delay
        pt, pt_held = interp(self.pt_buf, T)
        zm, _ = interp(self.zm_buf, T)    # zoom is only sent on change, so "held" is the normal state; not flagged

        arr = frame.to_ndarray(format="bgr24")   # (h, w, 3) uint8

        msg = PtzFrame()
        sec, nsec = divmod(t_wall - int(delay * 1e9), 1_000_000_000)
        msg.header.stamp.sec = sec
        msg.header.stamp.nanosec = nsec
        msg.header.frame_id = "camera"

        msg.image.header = msg.header
        msg.image.height, msg.image.width = arr.shape[0], arr.shape[1]
        msg.image.encoding = "bgr8"
        msg.image.is_bigendian = 0
        msg.image.step = arr.shape[1] * 3
        msg.image.data = arr.tobytes() #removed this: msg.image.data = arr.reshape(-1)

        msg.pan, msg.tilt = pt if pt else (NAN, NAN)
        msg.zoom = zm[0] if zm else NAN
        msg.pan_tilt_moving = self.pt_moving
        msg.zoom_moving = self.zm_moving
        msg.pose_held = pt_held

        self.pub.publish(msg)

        self.n_frames += 1
        self.n_held += pt_held
        if t_mono - self.t_log >= 5.0:
            dt = t_mono - self.t_log
            self.get_logger().info(f"{self.n_frames / dt:.1f} fps, {100 * self.n_held / self.n_frames:.0f}% held, delay {delay:.3f}s")
            self.n_frames = self.n_held = 0
            self.t_log = t_mono


def main():
    rclpy.init()
    node = FeedNode()
    threading.Thread(target=node.run, daemon=True).start()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
