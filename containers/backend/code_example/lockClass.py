"""TargetLock: follows one target between YOLO detections.

update_cnn       re-finds the target in a new set of YOLO tracks (same id, else nearest).
Both return a box (x1, y1, x2, y2), or None when the target is lost.
"""
import math

from code_example.kalmanClass import AngleKalman, hfov

LOCK_RADIUS = 0.15       # x image width: how far a new id may be and still count as our target
SEARCH_RADIUS = 0.6      # x image width: how far a track may be while lock_node searches (lost target)
LOCK_DEG, LOCK_DEG_S = 2.0, 10.0   # deg gate round the Kalman (+ deg/s * dt);
EDGE_MARGIN = 6          # px: while searching, boxes touching the image edge are skipped (often half/false)


# shortcut: no thread lock, safe because rclpy.spin runs one callback at a time; add one back for a MultiThreadedExecutor
class TargetLock:
    def __init__(self):
        self.release()

    def start(self, frame, box, track_id, cls):
        self.track_id, self.cls, self.box = track_id, cls, tuple(box)
        self.height, self.width = frame.shape[:2]   # kept: update_cnn needs them, also when a detection has no frame
        self.kf = None
        return True

    def release(self):
        self.track_id = self.cls = self.box = None
        self.kf = None

    def is_locked(self):
        return self.track_id is not None

    # ---------------------------------------------------------------- YOLO step
    def update_cnn(self, frame, tracks, search=False, view=None):
        """search=True: target lost, look wider (SEARCH_RADIUS) and skip boxes on the image edge."""
        if not self.is_locked():
            return None
        hit = next((t for t in tracks if t['id'] == self.track_id), None)
        if hit is None:                        # id changed -> nearest track inside the circle
            ox, oy = self._centre(self.box)
            radius = (SEARCH_RADIUS if search else LOCK_RADIUS) * self.width
            near = [(math.dist((ox, oy), self._centre(t['box'])), i) for i, t in enumerate(tracks)
                    if t['cls'] == self.cls and not (search and self._on_edge(t['box']))] #never jump to a different class, even if it is closer.
            near = [n for n in near if n[0] < radius]
            if self.kf and view and not search:   # in degrees around the Kalman instead: camera motion removed
                kp, kt = self.kf.ahead(view[0] - self.kf.t)
                near = [(math.hypot((p - kp + 180) % 360 - 180, t - kt), i) for i in range(len(tracks))
                        for p, t in [self._angle(tracks[i]['box'], view)] if tracks[i]['cls'] == self.cls]
                near = [n for n in near if n[0] < LOCK_DEG + LOCK_DEG_S * (view[0] - self.kf.t)]
            hit = tracks[min(near)[1]] if near else None
        if hit is None:
            return None
        self.track_id, self.cls, self.box = hit['id'], hit['cls'], tuple(hit['box'])
        return self.box

    # ---------------------------------------------------------------- Kalman in pan/tilt degrees
    def follow(self, view):
        """Feed the box to the Kalman; returns the filtered box (the plain box without a pose)."""
        if not view:
            return self.box
        p, t = self._angle(self.box, view)
        if self.kf is None:
            self.kf = AngleKalman(p, t, view[0])
        else:
            self.kf.step(view[0], p, t)
        return self.predict(view)

    def predict(self, view):
        """The box where the Kalman puts the target at this frame's time."""
        stamp, pan, tilt, zoom = view
        ppd = self.width / hfov(zoom)
        kp, kt = self.kf.ahead(stamp - self.kf.t)
        cx, cy = self.width / 2 + ((kp - pan + 180) % 360 - 180) * ppd, self.height / 2 - (kt - tilt) * ppd
        hw, hh = (self.box[2] - self.box[0]) / 2, (self.box[3] - self.box[1]) / 2
        return (cx - hw, cy - hh, cx + hw, cy + hh)

    def _angle(self, box, view):
        _, pan, tilt, zoom = view
        ppd = self.width / hfov(zoom)
        cx, cy = self._centre(box)
        return pan + (cx - self.width / 2) / ppd, tilt - (cy - self.height / 2) / ppd

    def _on_edge(self, box):
        x1, y1, x2, y2 = box
        m = EDGE_MARGIN
        return x1 <= m or y1 <= m or x2 >= self.width - m or y2 >= self.height - m

    @staticmethod
    def _centre(box):
        x1, y1, x2, y2 = box
        return (x1 + x2) / 2, (y1 + y2) / 2

