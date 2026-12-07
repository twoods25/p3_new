"""Kalman aim without camera. Run in the container: python3 test_kalman.py
A target flies at 10 deg/s right and 2 deg/s up while the camera pans 4 deg/s after it.
The controller must aim LEAD s ahead of the box (3 deg = 3 * ppd pixels right at lead 0.3),
fall back to the plain box without pose, and start over after a gap."""
import math

import rclpy
from std_msgs.msg import Float64MultiArray

from code_example import controller_node as c
from code_example.kalmanClass import hfov

assert abs(hfov(0) - 63.8) < 1e-6 and abs(hfov(1) - 2.2) < 1e-6 and hfov(0.3) > hfov(0.6), 'hfov table'

rclpy.init()
node = c.ControllerNode()
node.send = lambda pan, tilt: None          # never talk to the camera
W, H, ZOOM = c.W, c.H, 0.2
ppd = W / hfov(ZOOM)


def frame(t, cam_pan=None):
    """Box of the target at time t, and the camera pose, as lock_node publishes it."""
    tp, tt = 10.0 + 10.0 * t, 5.0 + 2.0 * t          # target direction (deg)
    cp, ct = 10.0 + 4.0 * t if cam_pan is None else cam_pan, 5.0
    cx, cy = W / 2 + (tp - cp) * ppd, H / 2 - (tt - ct) * ppd
    return [cx - 20, cy - 20, cx + 20, cy + 20, 0.0, t, cp, ct, ZOOM], (cx, cy)


for i in range(80):                                   # 2 s at 40 Hz
    data, (cx, cy) = frame(i / 40)
    node.speeds(data)
vp, vt = node.kf.x[2], node.kf.x[3]
print(f'Kalman speed {vp:.2f}, {vt:.2f} deg/s (true 10, 2)')
assert abs(vp - 10) < 0.5 and abs(vt - 2) < 0.5, 'Kalman must find the target speed with the camera moving'

data, (cx, cy) = frame(80 / 40)                          # one more frame on the same line
ax, ay = node.aim(cx, cy, data[5], *data[6:9])
lead = node.get_parameter('lead').value
print(f'aim is {ax - cx:.0f} px right, {cy - ay:.0f} px up of the box (expected ~{10 * lead * ppd:.0f}, ~{2 * lead * ppd:.0f})')
assert abs((ax - cx) - 10 * lead * ppd) < 0.05 * 10 * lead * ppd and ay < cy, 'aim must lead the box'

node.kf = None
before = node.kf
node.speeds(data[:6])                                  # no pose: plain box, no Kalman
assert node.kf is before is None, 'no pose -> no Kalman'
node.speeds(data[:6] + [math.nan] * 3)                 # NaN pose (feed not ready) -> plain box
assert node.kf is None, 'NaN pose -> no Kalman'

node.speeds(frame(10.0)[0]); node.kf.x[2] = 99.0       # stale speed...
node.speeds(frame(12.0)[0])                            # ...2 s later = new lock: start over
assert node.kf.x[2] == 0.0, 'gap > KF_GAP must restart the Kalman'

node.reset_pid()
assert node.kf is None, '[] / stop must clear the Kalman'
print('OK')

# detector: tracker sees conf >= 0.1, only conf >= 0.35 is published
import torch
from code_example import detector_node as dn
assert dn.TRACK_CONF == 0.1 and dn.PUBLISH_CONF == 0.35
B = type('B', (), dict(is_track=True, id=torch.tensor([1, 2]), cls=torch.tensor([0, 0]), conf=torch.tensor([0.2, 0.9]),
                      xyxy=torch.tensor([[0., 0, 10, 10], [5, 5, 20, 20]])))
R = type('R', (), dict(boxes=B, names={0: 'quadcopter'}))
out = dn.tracks_of(R)
assert [t['id'] for t in out] == [2], out
print('detector OK')
