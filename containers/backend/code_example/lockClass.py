"""TargetLock: follows one target between YOLO detections.

update_cnn       re-finds the target in a new set of YOLO tracks (same id, else nearest).
update_template  fills the gaps between detections by matching a grey template,
                 for at most LOCK_COAST seconds after YOLO last saw the target.
Both return a box (x1, y1, x2, y2), or None when the target is lost.
"""
import math
import time

import cv2

TEMPLATE_SCALE = 1.5     # template is 1.5x the box, so it includes some background
TEMPLATE_MIN = 24        # px, smallest template side
LOCK_RADIUS = 0.15       # x image width: how far a new id may be and still count as our target
LOCK_COAST = 4.0         # s the template may follow without YOLO
LOCK_MATCH_MIN = 0.55    # lowest match score (0..1) that counts as the target
LOCK_TMPL_UPDATE = 0.7   # match so good that we refresh the template
LOCK_SEARCH_PX = 120     # px, smallest search radius
SEARCH_RADIUS = 0.6      # x image width: how far a track may be while lock_node searches (lost target)
EDGE_MARGIN = 6          # px: while searching, boxes touching the image edge are skipped (often half/false)


# shortcut: no thread lock, safe because rclpy.spin runs one callback at a time; add one back for a MultiThreadedExecutor
class TargetLock:
    def __init__(self):
        self.release()

    def start(self, frame, box, track_id, cls):
        template = self._cut(frame, box)
        if template is None:
            return False
        self.track_id, self.cls, self.box, self.template = track_id, cls, tuple(box), template
        self.height, self.width = frame.shape[:2]   # kept: update_cnn needs them, also when a detection has no frame
        self.last_cnn = time.time()
        return True

    def release(self):
        self.track_id = self.cls = self.box = self.template = None
        self.last_cnn = 0.0

    def is_locked(self):
        return self.template is not None

    # ---------------------------------------------------------------- YOLO step
    def update_cnn(self, frame, tracks, search=False):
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
            hit = tracks[min(near)[1]] if near else None
        if hit is None:
            return None
        self.track_id, self.cls, self.box = hit['id'], hit['cls'], tuple(hit['box'])
        self.last_cnn = time.time()
        if frame is not None:
            self._refresh_template(frame)
        return self.box

    # ---------------------------------------------------------------- template step
    def update_template(self, frame):
        if frame is None or not self.is_locked() or time.time() - self.last_cnn > LOCK_COAST:
            return None
        h, w = frame.shape[:2]
        th, tw = self.template.shape
        cx, cy = self._centre(self.box)
        r = max(LOCK_SEARCH_PX, 3 * max(tw, th))
        a, b = int(max(0, cx - r)), int(max(0, cy - r))
        c, d = int(min(w, cx + r)), int(min(h, cy + r))
        if c - a <= tw or d - b <= th:         # search window smaller than the template
            return None
        window = cv2.cvtColor(frame[b:d, a:c], cv2.COLOR_BGR2GRAY)
        _, score, _, loc = cv2.minMaxLoc(cv2.matchTemplate(window, self.template, cv2.TM_CCOEFF_NORMED))
        if score < LOCK_MATCH_MIN:
            return None
        nx, ny = a + loc[0] + tw / 2, b + loc[1] + th / 2      # same box size, new centre
        bw, bh = self.box[2] - self.box[0], self.box[3] - self.box[1]
        self.box = (nx - bw / 2, ny - bh / 2, nx + bw / 2, ny + bh / 2)
        if score > LOCK_TMPL_UPDATE:           # last_cnn is NOT touched: only YOLO resets the coast timer
            self._refresh_template(frame)
        return self.box

    # ---------------------------------------------------------------- helpers
    def _refresh_template(self, frame):
        """Cut a new template at the current box; keep the old one if the cut fails."""
        new = self._cut(frame, self.box)
        if new is not None:
            self.template = new

    def _on_edge(self, box):
        x1, y1, x2, y2 = box
        m = EDGE_MARGIN
        return x1 <= m or y1 <= m or x2 >= self.width - m or y2 >= self.height - m

    @staticmethod
    def _centre(box):
        x1, y1, x2, y2 = box
        return (x1 + x2) / 2, (y1 + y2) / 2

    @staticmethod
    def _cut(frame, box):
        """Grey square around the box centre, or None if it falls outside the image."""
        h, w = frame.shape[:2]
        x1, y1, x2, y2 = box
        cx, cy = TargetLock._centre(box)
        half = max(TEMPLATE_MIN / 2, (x2 - x1) * TEMPLATE_SCALE / 2, (y2 - y1) * TEMPLATE_SCALE / 2)
        a, b = int(max(0, cx - half)), int(max(0, cy - half))
        c, d = int(min(w, cx + half)), int(min(h, cy + half))
        if c - a < 8 or d - b < 8:
            return None
        return cv2.cvtColor(frame[b:d, a:c], cv2.COLOR_BGR2GRAY)