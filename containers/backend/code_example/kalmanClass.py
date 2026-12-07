"""AngleKalman: the locked target's direction (pan/tilt degrees), with the camera's own motion removed."""
import math

import numpy as np

HFOV_WIDE, HFOV_TELE = 63.8, 2.2   # degrees, Q6225-LE datasheet (zoom 0 and 1)
Q = 20.0     # deg/s^2: how hard the target may turn
R = 0.05     # deg: measurement noise of one box centre


def hfov(zoom):
    """Horizontal field of view (deg) at ONVIF zoom 0..1. shortcut: log-linear guess, no calibration yet."""
    t_wide, t_tele = math.tan(math.radians(HFOV_WIDE / 2)), math.tan(math.radians(HFOV_TELE / 2))
    return math.degrees(2 * math.atan(t_wide * (t_tele / t_wide) ** min(1.0, max(0.0, zoom))))


class AngleKalman:
    """Constant-velocity Kalman filter on (pan, tilt, pan speed, tilt speed)."""

    def __init__(self, pan, tilt, t):
        self.x, self.P, self.t = np.array([pan, tilt, 0.0, 0.0]), np.diag([R * R, R * R, 400.0, 400.0]), t

    def step(self, t, pan, tilt):
        dt, self.t = max(1e-3, t - self.t), t
        F = np.eye(4); F[0, 2] = F[1, 3] = dt
        G = np.array([[dt * dt / 2, 0], [0, dt * dt / 2], [dt, 0], [0, dt]])
        self.x, self.P = F @ self.x, F @ self.P @ F.T + G @ G.T * Q ** 2
        z = np.array([self.x[0] + (pan - self.x[0] + 180) % 360 - 180, tilt])   # pan wraps at +-180
        S = self.P[:2, :2] + np.eye(2) * R ** 2
        K = self.P[:, :2] @ np.linalg.inv(S)
        self.x, self.P = self.x + K @ (z - self.x[:2]), self.P - K @ self.P[:2, :]

    def ahead(self, dt):
        """(pan, tilt) dt seconds after the last step."""
        return self.x[0] + self.x[2] * dt, self.x[1] + self.x[3] * dt
