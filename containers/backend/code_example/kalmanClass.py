"""AngleKalman: where the locked target points (pan/tilt degrees), and where it will point LEAD s later.

Pixels alone mix the target's motion with the camera's own motion. Adding the frame's pose
(pan/tilt from PtzFrame) gives the target's direction in the world, which a constant-velocity
model can predict. Taken from ~/ptz/track_lab/vptz.py, where a 0.3 s lead kept a wild drone in view
100 % of the time vs 90 % when aiming at the box (virtual PTZ with the measured delays).
"""
import math

import numpy as np

HFOV_WIDE, HFOV_TELE = 63.8, 2.2   # degrees, Q6225-LE datasheet (zoom 0 and 1)
Q = 20.0     # deg/s^2: how hard the target may turn (higher = follows turns faster, noisier)
R = 0.05     # deg: measurement noise of one box centre


def hfov(zoom):
    """Horizontal field of view (deg) at ONVIF zoom 0..1.
    shortcut: assumes focal length is log-linear in zoom, upgrade with a calibrate_fov.py table."""
    t_wide = math.tan(math.radians(HFOV_WIDE / 2))
    t_tele = math.tan(math.radians(HFOV_TELE / 2))
    return math.degrees(2 * math.atan(t_wide * (t_tele / t_wide) ** min(1.0, max(0.0, zoom))))


class AngleKalman:
    """Constant-velocity Kalman filter on (pan, tilt, pan speed, tilt speed)."""

    def __init__(self, pan, tilt, t):
        self.x = np.array([pan, tilt, 0.0, 0.0])
        self.P = np.diag([R * R, R * R, 400.0, 400.0])   # speed unknown at the start
        self.t = t

    def step(self, t, pan, tilt):
        dt = max(1e-3, t - self.t)
        self.t = t
        F = np.eye(4); F[0, 2] = F[1, 3] = dt
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + G @ G.T * Q ** 2
        z = np.array([self.x[0] + (pan - self.x[0] + 180) % 360 - 180, tilt])   # pan wraps at +-180
        Hm = np.zeros((2, 4)); Hm[0, 0] = Hm[1, 1] = 1
        S = Hm @ self.P @ Hm.T + np.eye(2) * R ** 2
        K = self.P @ Hm.T @ np.linalg.inv(S)
        self.x = self.x + K @ (z - Hm @ self.x)
        self.P = (np.eye(4) - K @ Hm) @ self.P

    def ahead(self, lead):
        """(pan, tilt) the target will have lead seconds after the last step."""
        return self.x[0] + self.x[2] * lead, self.x[1] + self.x[3] * lead
