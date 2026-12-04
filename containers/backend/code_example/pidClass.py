"""AxisPID: one PID per axis, taken over from ptz_control.py (the program used for the Oct/Nov recordings).

The error is the target's distance from the image centre in -1..1 (fraction of half the width/height).
The output is -1..1; controller_node multiplies it by SPEED. update() is called once per detection,
so I and D use the real time between measurements (dt from the detection stamps).
"""
KP = 0.8         # steer towards the target
KI = 0.2         # removes a steady lag behind a moving target
KD = 0.1         # damps overshoot (per second the error changes)
I_MAX = 0.2      # ceiling on the I contribution (anti-windup)
D_SMOOTH = 0.5   # 0..1, low-pass on D (higher = smoother)
DEADZONE = 0.05  # error this small is ignored (soft: subtracted, so the output never jumps)


class AxisPID:
    def __init__(self):
        self.reset()

    def reset(self):
        self.integral = 0.0
        self.prev_error = None
        self.deriv = 0.0
        self.output = 0.0

    def update(self, error, dt):
        # Soft deadzone: subtract it instead of cutting to 0, so the output does not jump at the edge.
        mag = max(0.0, abs(error) - DEADZONE)
        e = mag if error >= 0 else -mag
        if self.prev_error is not None and dt > 0:
            raw = (e - self.prev_error) / dt
            self.deriv = D_SMOOTH * self.deriv + (1 - D_SMOOTH) * raw
        if self.prev_error is not None and e * self.prev_error < 0:
            self.integral = 0.0         # crossed the centre: forget the old error (no overshoot)
        self.prev_error = e
        p = KP * e
        d = KD * self.deriv
        if abs(p + KI * self.integral + d) < 1.0:   # anti-windup: integrate only when not already at the limit
            self.integral += e * dt
        i_lim = I_MAX / KI if KI else 0.0
        self.integral = max(-i_lim, min(i_lim, self.integral))
        self.output = max(-1.0, min(1.0, p + KI * self.integral + d))
        return self.output
