"""Black-box module test of sweep_node in a virtual environment.

The script plays the rest of the system around sweep_node:
  - a simulated PTZ camera: it integrates the speed commands on ptz/sweep into pan/tilt
    and publishes camera/position at 5 Hz, like position_node does
  - the detector (detector/tracks), lock_node (target_coordinates) and the GUI
    (sweep/config, ptz/stop)
It listens on ptz/sweep and sweep/state and checks each case against its pass criterion.

No camera, video or GPU is needed. Run with nothing else on the ROS domain, so that no
real position_node or controller_node takes part (the script refuses to start otherwise):
    terminal A:  ros2 run code_example sweep_node
    terminal B:  python3 test_sweep.py
A fresh sweep_node gives the cleanest run (T1-T2 expect it to start from row 0).
"""
import json
import sys
import time
from collections import namedtuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, Float32MultiArray, Float64MultiArray, String

# simulated camera
MAX_DEG_S = 150.0   # deg/s at speed command 100 (Axis Q6225-LE max pan speed, Requirements)
SIM_DT = 0.02       # camera simulation step, s
POS_DT = 0.2        # camera/position period, s (position_node polls every 0.2 s)

# the node's settings under test (must match sweep_node.DEFAULTS / TILT_TOL / RESUME_AFTER)
DEFAULTS = {'enabled': True, 'pan_speed': 30.0, 'pan_center': 0.0, 'pan_width': 180.0,
            'tilt_min': 10.0, 'tilt_max': 50.0, 'tilt_step': 20.0}
ROWS = [10.0, 30.0, 50.0]
TILT_TOL = 2.0
RESUME_AFTER = 3.0
TICK = 0.1          # sweep_node command period, s

# pass limits
STOP_LATENCY = 0.2               # s from detection / stop to the [0, 0] command
RESUME_WINDOW = (RESUME_AFTER - 0.05, RESUME_AFTER + 0.3)
RATE_HZ, RATE_TOL = 1 / TICK, 1.0
STATE_HZ, STATE_TOL = 1.0, 0.2
ROW_TOL = TILT_TOL + 1.0         # camera tilt when panning starts vs. the row


def edge_tol(pan_speed):
    """Allowed pan past a sector edge / past 360 deg: the node sees the position up to one
    position period late and acts on it at its next tick; after switching row it sends one more
    pan command before it starts tilting (one tick more). + 1 deg margin."""
    return pan_speed / 100 * MAX_DEG_S * (POS_DT + 2 * TICK) + 1.0


def wrap(a):
    """Angle to -180..180."""
    return (a + 180.0) % 360.0 - 180.0


Cmd = namedtuple('Cmd', 't pan tilt heading cam_tilt travel')   # one ptz/sweep message + camera state


class Tester(Node):
    def __init__(self):
        super().__init__('sweep_tester')
        self.pan = self.tilt = 0.0           # simulated camera, raw degrees
        self.travel = 0.0                    # total degrees panned
        self.cmd = (0.0, 0.0)                # last speed command, persists like continuouspantiltmove
        self.cam_on = False                  # publish camera/position or not
        self.last_pos = 0.0                  # stamp of the last camera/position
        self.cmds, self.states = [], []

        self.pos_pub = self.create_publisher(Float64MultiArray, 'camera/position', 5)
        self.tracks_pub = self.create_publisher(String, 'detector/tracks', 5)
        self.target_pub = self.create_publisher(Float64MultiArray, 'target_coordinates', 5)
        self.config_pub = self.create_publisher(String, 'sweep/config', 5)
        self.stop_pub = self.create_publisher(Empty, 'ptz/stop', 5)
        self.create_subscription(Float32MultiArray, 'ptz/sweep', self.on_cmd, 50)
        self.create_subscription(String, 'sweep/state', self.on_state, 10)
        self.create_timer(SIM_DT, self.step)
        self.create_timer(POS_DT, self.publish_position)

    # ------------------------------------------------------------ simulated camera
    def step(self):
        dp = self.cmd[0] / 100 * MAX_DEG_S * SIM_DT
        self.pan = wrap(self.pan + dp)
        self.travel += abs(dp)
        self.tilt = max(-90.0, min(90.0, self.tilt + self.cmd[1] / 100 * MAX_DEG_S * SIM_DT))

    def heading(self):
        return self.pan % 360.0

    def publish_position(self):
        if self.cam_on:
            self.last_pos = time.time()
            self.pos_pub.publish(Float64MultiArray(
                data=[self.pan, self.tilt, 1.0, self.heading(), self.last_pos]))

    def on_cmd(self, msg):
        self.cmd = (float(msg.data[0]), float(msg.data[1]))
        self.cmds.append(Cmd(time.time(), *self.cmd, self.heading(), self.tilt, self.travel))

    def on_state(self, msg):
        self.states.append((time.time(), json.loads(msg.data)))

    # ------------------------------------------------------------ the rest of the system
    def tracks(self, tracks):
        self.tracks_pub.publish(String(data=json.dumps(
            {'det_id': 1, 'stamp': time.time(), 'tracks': tracks})))

    def target(self, data):
        self.target_pub.publish(Float64MultiArray(data=data))

    def config(self, raw):
        self.config_pub.publish(String(data=raw if isinstance(raw, str) else json.dumps(raw)))
        self.listen(0.3)

    # ------------------------------------------------------------ helpers
    def listen(self, seconds, until=None):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if until and until():
                return True
        return False

    def alive(self):
        return 'sweep_node' in self.get_node_names()

    def moving(self, after=0.0):
        """Non-zero commands received after time `after`."""
        return [c for c in self.cmds if c.t > after and (c.pan, c.tilt) != (0.0, 0.0)]

    def make_sweep(self, timeout=6.0):
        """Wait until the node is sending movement commands."""
        t0 = time.time()
        return self.listen(timeout, until=lambda: self.moving(t0))

    def state(self):
        return self.states[-1][1] if self.states else {}


def segments(cmds):
    """Split a command log into pan segments (runs of commands with pan != 0).
    A segment ends at the first command that stops panning or turns the other way; the
    camera's heading then is where the camera turned.
    Runs of fewer than 3 commands are dropped: after a row change the node sends one pan
    command at the old tilt before it starts tilting to the new row."""
    segs, cur = [], None
    for c in cmds:
        sign = (c.pan > 0) - (c.pan < 0)
        if cur and sign != cur['sign']:
            cur.update(end_heading=c.heading, end_travel=c.travel)
            segs.append(cur)
            cur = None
        if sign and cur is None:
            cur = {'sign': sign, 'start': c, 'cmds': []}
        if cur:
            cur['cmds'].append(c)
    return [s for s in segs if len(s['cmds']) >= 3]


# ================================================================== cases
def case_no_position(t):
    t.cmds.clear()
    t.listen(1.5)
    return not t.cmds, f'{len(t.cmds)} commands without camera position'


def case_start(t):
    t.cmds.clear()
    t.cam_on = True
    t0 = time.time()
    t.listen(2.0, until=lambda: t.cmds)
    if not t.cmds:
        return False, 'no command after camera position started'
    c = t.cmds[0]
    ok = c.pan == 0.0 and c.tilt > 0.0 and c.t - t0 <= 0.5
    return ok, f'first command [{c.pan:g}, {c.tilt:g}] after {c.t - t0:.2f} s (camera tilt 0, below row 10)'


def case_pattern(t):
    """Let it sweep through all rows once and judge the pattern (T3-T8)."""
    t0 = time.time()
    t.listen(45.0, until=lambda: len(segments([c for c in t.cmds])) >= 5)
    segs = segments(t.cmds)
    if len(segs) < 5:
        return [('T3-T8 sweep pattern', False, f'only {len(segs)} pan segments in 45 s')]
    segs = segs[:5]
    out = []

    # T3: on the row before panning
    errs = [min(abs(s['start'].cam_tilt - r) for r in ROWS) for s in segs]
    out.append(('T3  on row before panning', max(errs) <= ROW_TOL,
                f'tilt at pan start {[round(s["start"].cam_tilt, 1) for s in segs]}, max error {max(errs):.2f} deg'))

    # T4: pan command = pan_speed, tilt 0, first direction + (camera started at offset 0)
    bad = [c for s in segs for c in s['cmds'] if abs(c.pan) != DEFAULTS['pan_speed'] or c.tilt != 0.0]
    out.append(('T4  pan cmd = +-pan_speed, tilt 0', not bad and segs[0]['sign'] > 0,
                f'{sum(len(s["cmds"]) for s in segs)} pan commands, {len(bad)} wrong, first direction {segs[0]["sign"]:+d}'))

    # T5: turns at the sector edges
    half, tol = DEFAULTS['pan_width'] / 2, edge_tol(DEFAULTS['pan_speed'])
    over = [s['sign'] * wrap(s['end_heading'] - DEFAULTS['pan_center']) - half for s in segs]
    alt = all(a['sign'] == -b['sign'] for a, b in zip(segs, segs[1:]))
    out.append(('T5  turns at sector edges +-90', alt and all(-0.5 <= o <= tol for o in over),
                f'overshoot {[round(o, 1) for o in over]} deg (limit {tol:.1f}), alternating {alt}'))

    # T6: next row after every turn, 10 -> 30 -> 50 -> 10
    rows = [min(ROWS, key=lambda r: abs(s['start'].cam_tilt - r)) for s in segs]
    i0 = ROWS.index(rows[0])
    expected = [ROWS[(i0 + k) % len(ROWS)] for k in range(len(rows))]
    out.append(('T6  row order', rows == expected, f'rows {rows}, expected {expected}'))

    # T7: command rate while sweeping
    win = [c for c in t.cmds if c.t >= segs[0]['start'].t and c.t <= segs[-1]['cmds'][-1].t]
    rate = (len(win) - 1) / (win[-1].t - win[0].t)
    out.append(('T7  command rate', abs(rate - RATE_HZ) <= RATE_TOL, f'{rate:.2f} Hz over {win[-1].t - win[0].t:.1f} s'))

    # T8: sweep/state at 1 Hz with the right content
    st = [(ts, s) for ts, s in t.states if ts >= t0]
    srate = (len(st) - 1) / (st[-1][0] - st[0][0]) if len(st) > 1 else 0.0
    s = t.state()
    content = (s.get('rows') == ROWS and s.get('sweeping') is True and s.get('enabled') is True
               and all(s.get(k) == v for k, v in DEFAULTS.items()))
    out.append(('T8  sweep/state 1 Hz + content', abs(srate - STATE_HZ) <= STATE_TOL and content,
                f'{srate:.2f} Hz, content {"ok" if content else s}'))
    return out


def halt_case(t, publish, hold):
    """publish() is called every 0.1 s for `hold` s (once if hold = 0). Expect [0, 0] within
    STOP_LATENCY, no movement while it keeps coming, resume RESUME_AFTER after the last one."""
    if not t.make_sweep():
        return False, 'node was not sweeping before the case'
    t0 = time.time()
    publish()
    t_last = t0
    while time.time() - t0 < hold:
        t.listen(0.1)
        publish()
        t_last = time.time()
    t.listen(RESUME_AFTER + 2.0, until=lambda: t.moving(t_last + 0.5))
    after = [c for c in t.cmds if c.t >= t0]
    if not after or (after[0].pan, after[0].tilt) != (0.0, 0.0):
        return False, f'first command after detection {after[:1]}, expected [0, 0]'
    stop = after[0].t - t0
    moves = t.moving(t0)
    if not moves:
        return False, f'stopped after {stop:.3f} s but never resumed'
    resume = moves[0].t - t_last
    ok = stop <= STOP_LATENCY and RESUME_WINDOW[0] <= resume <= RESUME_WINDOW[1]
    return ok, f'stop after {stop:.3f} s, resumed {resume:.2f} s after the last one'


def keeps_sweeping(t, publish, seconds=2.0):
    """publish() every 0.1 s; the node must neither stop nor die."""
    if not t.make_sweep():
        return False, 'node was not sweeping before the case'
    t0 = time.time()
    while time.time() - t0 < seconds:
        publish()
        t.listen(0.1)
    after = [c for c in t.cmds if c.t >= t0]
    stops = [c for c in after if (c.pan, c.tilt) == (0.0, 0.0)]
    ok = not stops and len(after) >= seconds / TICK * 0.8 and t.alive()
    return ok, f'{len(after)} commands in {seconds:g} s, {len(stops)} stops, node alive {t.alive()}'


def case_bad_tracks(t):
    bad = ['not json', '{"det_id": 1}', '[1, 2]', '']
    i = iter(bad * 10)
    return keeps_sweeping(t, lambda: t.tracks_pub.publish(String(data=next(i))))


def case_speed(t):
    t.make_sweep()
    t.config({'pan_speed': 60})
    t0 = time.time()
    t.listen(15.0, until=lambda: len([c for c in t.cmds if c.t > t0 and c.pan]) >= 5)
    pans = [abs(c.pan) for c in t.cmds if c.t > t0 and c.pan]
    s = t.state().get('pan_speed')
    t.config({'pan_speed': DEFAULTS['pan_speed']})
    ok = pans and all(p == 60.0 for p in pans) and s == 60.0
    return ok, f'pan commands {sorted(set(pans))}, state pan_speed {s}'


def stop_then_enable(t, stop, name):
    if not t.make_sweep():
        return False, 'node was not sweeping before the case'
    t0 = time.time()
    stop()
    t.listen(2.5)
    after = [c for c in t.cmds if c.t >= t0]
    first_ok = after and (after[0].pan, after[0].tilt) == (0.0, 0.0) and after[0].t - t0 <= TICK + STOP_LATENCY
    s = t.state()
    state_ok = s.get('enabled') is False and s.get('sweeping') is False
    quiet = len(after) == 1
    t1 = time.time()
    t.config({'enabled': True})
    t.listen(1.0, until=lambda: t.moving(t1))
    resumed = t.moving(t1)
    resume = resumed[0].t - t1 if resumed else float('inf')
    ok = first_ok and state_ok and quiet and resume <= 0.5
    return ok, (f'{name}: stop {"ok" if first_ok else after[:1]}, {len(after)} cmd(s) in 2.5 s, '
                f'state enabled={s.get("enabled")} sweeping={s.get("sweeping")}, re-enabled -> moving after {resume:.2f} s')


def case_bad_config(t):
    t.make_sweep()
    for raw in ['abc', '{"pan_speed": "fast"}', '[1, 2]', '5', '{"unknown": 1}']:
        t.config(raw)
    s = t.state()
    unchanged = all(s.get(k) == v for k, v in DEFAULTS.items())
    t0 = time.time()
    t.listen(1.0)
    moving = len(t.moving(t0))
    ok = unchanged and moving >= 5 and t.alive()
    return ok, f'settings unchanged {unchanged}, {moving} commands in 1 s after, node alive {t.alive()}'


def case_position_lost(t):
    if not t.make_sweep():
        return False, 'node was not sweeping before the case'
    t.cam_on = False
    t.listen(POS_DT)                     # let the last position go out
    t_last = t.last_pos
    t.listen(3.0)
    after = [c for c in t.cmds if c.t > t_last]
    stops = [c for c in after if (c.pan, c.tilt) == (0.0, 0.0)]
    stop = stops[0].t - t_last if stops else float('inf')
    quiet = stops and not [c for c in after if c.t > stops[0].t]
    t.cam_on = True
    t1 = time.time()
    t.listen(1.5, until=lambda: t.moving(t1))
    resumed = t.moving(t1)
    resume = resumed[0].t - t1 if resumed else float('inf')
    ok = 1.0 <= stop <= 1.0 + TICK + 0.1 and quiet and resume <= 0.5
    return ok, (f'stop {stop:.2f} s after the last position, silent after: {bool(quiet)}, '
                f'moving {resume:.2f} s after position came back')


def case_full_circle(t):
    t.make_sweep()
    t.config({'pan_width': 360, 'pan_speed': 100})
    t0 = time.time()
    done = lambda: len(segments([c for c in t.cmds if c.t > t0])) >= 3
    t.listen(20.0, until=done)
    segs = segments([c for c in t.cmds if c.t > t0])
    t.config(DEFAULTS)
    if len(segs) < 3:
        return False, f'only {len(segs)} pan segments in 20 s'
    full = segs[1:3]                     # the first one started before the config change
    turns = [s['end_travel'] - s['start'].travel for s in full]
    tol = edge_tol(100)
    one_way = len({s['sign'] for s in segs}) == 1
    ok = one_way and all(360.0 <= x <= 360.0 + tol for x in turns)
    return ok, f'turned {[round(x, 1) for x in turns]} deg per row (360..{360 + tol:.0f}), one direction {one_way}'


def case_wrap(t):
    t.make_sweep()
    center, width = 180.0, 60.0
    t.config({'pan_center': center, 'pan_width': width})
    t0 = time.time()
    t.listen(30.0, until=lambda: len(segments([c for c in t.cmds if c.t > t0])) >= 4)
    segs = segments([c for c in t.cmds if c.t > t0])[1:4]   # skip the move into the sector
    t.config(DEFAULTS)
    if len(segs) < 3:
        return False, f'only {len(segs)} full pan segments'
    tol = edge_tol(DEFAULTS['pan_speed'])
    over = [s['sign'] * wrap(s['end_heading'] - center) - width / 2 for s in segs]
    ends = [round(s['end_heading'], 1) for s in segs]
    alt = all(a['sign'] == -b['sign'] for a, b in zip(segs, segs[1:]))
    ok = alt and all(-0.5 <= o <= tol for o in over)
    return ok, f'turned at headings {ends} (edges 150/210), overshoot {[round(o, 1) for o in over]} (limit {tol:.1f})'


def main():
    rclpy.init()
    t = Tester()
    t.listen(2.0)    # let discovery find sweep_node
    if not t.alive():
        print('FAIL  sweep_node is not running. Start it in terminal A first.')
        return 2
    if t.count_publishers('camera/position') > 1 or t.count_subscribers('ptz/sweep') > 1:
        print('ABORT another camera/position publisher or ptz/sweep subscriber (position_node/'
              'controller_node?) is running on this ROS domain. Run the test alone.')
        return 2

    t.config(DEFAULTS)
    results = []

    def run(name, fn, *args):
        if not t.alive():
            results.append((name, False, 'sweep_node is dead (see terminal A)'))
            return
        out = fn(t, *args)
        results.extend(out if isinstance(out, list) else [(name, *out)])
        print(f'  done: {name}', flush=True)

    target = [900.0, 500.0, 1000.0, 580.0, 1.0, 0.0]    # x1, y1, x2, y2, det_id, stamp
    track = [{'id': 1, 'cls': 'drone', 'conf': 0.9, 'width': 30, 'box': [900, 500, 930, 520]}]

    run('T1  no camera position -> no cmd', case_no_position)
    run('T2  start: tilt to row first', case_start)
    run('T3-T8 sweep pattern', case_pattern)
    run('T9  one detection -> stop, resume', halt_case, lambda: t.tracks(track), 0.0)
    run('T10 detections 5 s -> held', halt_case, lambda: t.tracks(track), 5.0)
    run('T11 empty detections -> sweep', keeps_sweeping, lambda: t.tracks([]))
    run('T12 lock target -> stop, resume', halt_case, lambda: t.target(target), 0.0)
    run('T13 empty lock target -> sweep', keeps_sweeping, lambda: t.target([]))
    run('T14 malformed detector/tracks', case_bad_tracks)
    run('T15 config pan_speed 60', case_speed)
    run('T16 config enabled false/true', stop_then_enable, lambda: t.config({'enabled': False}), 'enabled=false')
    run('T17 ptz/stop', stop_then_enable, lambda: t.stop_pub.publish(Empty()), 'ptz/stop')
    run('T18 malformed sweep/config', case_bad_config)
    run('T19 camera position lost', case_position_lost)
    run('T20 full circle (width 360)', case_full_circle)
    run('T21 sector across +-180', case_wrap)

    t.config(DEFAULTS)
    print()
    for name, ok, info in results:
        print(f'{"PASS" if ok else "FAIL"}  {name:36s} {info}')
    passed = sum(ok for _, ok, _ in results)
    print(f'\n{passed}/{len(results)} passed')
    t.destroy_node()
    rclpy.shutdown()
    return 0 if passed == len(results) else 1


if __name__ == '__main__':
    sys.exit(main())
