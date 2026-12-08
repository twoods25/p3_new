#!/usr/bin/env python3
"""controller_test: black-box test of controller_node (T1-T10), no camera needed.

How it works
  * A local HTTP server pretends to be the Axis camera and records every VAPIX GET
    (continuouspantiltmove, continuouszoommove, autofocus).
  * Every test starts a FRESH controller_node as a subprocess. The child sets
    code_example.credentials.CAMERA_IP = '127.0.0.1:<port>' BEFORE importing the node,
    so no source file is changed.
  * This script publishes on target_coordinates, ptz/stop, ptz/sweep, ptz/zoom and
    checks what arrives at the mock server. Prints [PASS] / [FAIL] / [INFO].

Run inside the container (workspace sourced):
    python3 controller_test.py            # all tests
    python3 controller_test.py T3 T5      # only some
Note: the node under test is the INSTALLED code_example package (rebuild if you edit it
and do not use --symlink-install).
"""
import math
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, Float32MultiArray, Float64MultiArray, Int32

from code_example.credentials import V_MAX, FRAME_WIDTH as W, FRAME_HEIGHT as H
from code_example.controller_node import (SPEED, TIMEOUT, ZOOM_SEARCH, ZOOM_SPEED,
                                          ZOOM_IN_ENTER, ZOOM_IN_EXIT,
                                          ZOOM_OUT_ENTER, ZOOM_OUT_EXIT, ZOOM_CENTER)
from code_example.pidClass import KP, DEADZONE

MID = 0.005   # box area as share of the frame: between zoom-in exit (0.1 %) and zoom-out exit (1 %) -> no auto zoom
SWEEP = [25.0, -10.5]   # exactly representable in Float32

# ----------------------------------------------------------------------------- output
TAG = ''
COUNT = {'PASS': 0, 'FAIL': 0, 'INFO': 0}


def check(cond, msg):
    key = 'PASS' if cond else 'FAIL'
    COUNT[key] += 1
    print(f'[{key}] {TAG}: {msg}', flush=True)
    return cond


def info(msg):
    COUNT['INFO'] += 1
    print(f'[INFO] {TAG}: {msg}', flush=True)


# ----------------------------------------------------------------------------- mock camera
class Mock:
    def __init__(self):
        self.lock = threading.Lock()
        self.log = []          # (time, key, value, mode)
        self.mode = 'ok'       # ok | 500 | drop | slow

    def add(self, key, val, mode):
        with self.lock:
            self.log.append((time.time(), key, val, mode))

    def reset(self):
        with self.lock:
            self.log.clear()
        self.mode = 'ok'

    def mark(self):
        with self.lock:
            return len(self.log)

    def since(self, m=0, mode=None):
        with self.lock:
            es = list(self.log[m:])
        return [e for e in es if mode is None or e[3] == mode]


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        mock = self.server.mock
        mode = mock.mode
        for k, v in parse_qs(urlparse(self.path).query).items():
            mock.add(k, v[0], mode)
        if mode == 'drop':            # close without answering -> ConnectionError on the client
            self.close_connection = True
            return
        if mode == 'slow':            # longer than the node's 0.5 s timeout
            time.sleep(1.0)
        try:
            if mode == '500':
                self.send_error(500)
            else:
                self.send_response(200)
                self.send_header('Content-Length', '0')
                self.end_headers()
        except OSError:
            pass


class Server(ThreadingHTTPServer):
    daemon_threads = True

    def handle_error(self, request, client_address):
        pass


mock = Mock()
server = Server(('127.0.0.1', 0), Handler)
server.mock = mock
PORT = server.server_address[1]
threading.Thread(target=server.serve_forever, daemon=True).start()


def pt(es):    # [(t, pan, tilt)]
    return [(t, *map(float, v.split(','))) for t, k, v, m in es if k == 'continuouspantiltmove']


def za(es):    # zoom + autofocus requests in order, as (key, value)
    return [(k, v) for t, k, v, m in es if k in ('continuouszoommove', 'autofocus')]


def zoom_vals(es):
    return [int(float(v)) for t, k, v, m in es if k == 'continuouszoommove']


def has_run(seq, run):
    return any(seq[i:i + len(run)] == run for i in range(len(seq) - len(run) + 1))


ZOOM_STOP = [('continuouszoommove', '0'), ('autofocus', 'off'), ('autofocus', 'on')]


def wait_for(fn, timeout=2.0, step=0.02):
    end = time.time() + timeout
    while time.time() < end:
        if fn():
            return True
        time.sleep(step)
    return fn()


# ----------------------------------------------------------------------------- ROS side
rclpy.init()
ros = Node('controller_test')
pub_target = ros.create_publisher(Float64MultiArray, 'target_coordinates', 5)
pub_stop = ros.create_publisher(Empty, 'ptz/stop', 5)
pub_sweep = ros.create_publisher(Float32MultiArray, 'ptz/sweep', 5)
pub_zoom = ros.create_publisher(Int32, 'ptz/zoom', 5)


def box(cx, cy, frac):
    """[x1, y1, x2, y2, det_id, stamp] with 16:9 box covering `frac` of the frame."""
    w = math.sqrt(frac * W * H * 16 / 9)
    h = w * 9 / 16
    return [cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2, 1.0, time.time()]


def target(cx, cy, frac, n=5, hz=10.0):
    for _ in range(n):
        pub_target.publish(Float64MultiArray(data=box(cx, cy, frac)))
        time.sleep(1.0 / hz)


def lost():
    pub_target.publish(Float64MultiArray(data=[]))


def sweep(vals=SWEEP):
    pub_sweep.publish(Float32MultiArray(data=list(vals)))


def zoom_cmd(v):
    pub_zoom.publish(Int32(data=v))


def first_cmd(err):
    """pan/tilt speed of the FIRST message after a reset (no I, no D): P with soft deadzone."""
    e = max(0.0, abs(err) - DEADZONE)
    out = min(1.0, KP * e)
    return round(max(-V_MAX, min(V_MAX, math.copysign(out, err) * SPEED)))


# ----------------------------------------------------------------------------- node under test
CHILD = ("import code_example.credentials as c; c.CAMERA_IP = '127.0.0.1:{port}'; "
         "from code_example.controller_node import main; main()")


class Rig:
    """Fresh controller_node subprocess + handshake. Use as: r = Rig(); ... r.close()"""

    def __init__(self):
        mock.reset()
        self.out = []
        self.proc = subprocess.Popen([sys.executable, '-u', '-c', CHILD.format(port=PORT)],
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        threading.Thread(target=self._read, daemon=True).start()
        # handshake: spam ptz/stop until the node answers with 0,0 (proves it is up and subscribed)
        end = time.time() + 20
        up = False
        while time.time() < end and not up:
            if self.proc.poll() is not None:
                raise RuntimeError('controller_node died on start:\n' + ''.join(self.out[-15:]))
            pub_stop.publish(Empty())
            up = wait_for(lambda: len(pt(mock.since())) > 0, 0.25)
        if not up:
            raise RuntimeError('controller_node did not answer within 20 s')
        time.sleep(0.5)       # let queued handshake stops drain
        mock.reset()

    def _read(self):
        for line in self.proc.stdout:
            self.out.append(line)

    def alive(self):
        return self.proc.poll() is None

    def close(self):
        if self.alive():
            self.proc.send_signal(signal.SIGINT)
            try:
                self.proc.wait(3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()


# ----------------------------------------------------------------------------- tests
def t1():
    """Target dead-centre -> pan/tilt 0,0 (and no zoom)."""
    r = Rig()
    try:
        target(W / 2, H / 2, MID, n=5)
        time.sleep(0.2)
        es = mock.since()
        cmds = pt(es)
        check(len(cmds) >= 1, f'{len(cmds)} pan/tilt requests received')
        check(all(p == 0 and t == 0 for _, p, t in cmds), f'all commands are 0,0: {[(p, t) for _, p, t in cmds]}')
        check(zoom_vals(es) == [], 'no zoom request for a mid-sized centred box')
    finally:
        r.close()


def t2():
    """Quadrants + corners: right=+pan, down=-tilt, speeds within limits."""
    r = Rig()
    try:
        cases = [('upper-right', .75 * W, .25 * H), ('upper-left', .25 * W, .25 * H),
                 ('lower-right', .75 * W, .75 * H), ('lower-left', .25 * W, .75 * H),
                 ('corner top-left', 0, 0), ('corner top-right', W, 0),
                 ('corner bottom-left', 0, H), ('corner bottom-right', W, H)]
        peak = 0
        for name, cx, cy in cases:
            m = mock.mark()
            target(cx, cy, MID, n=8)
            time.sleep(0.15)
            cmds = pt(mock.since(m))
            if not check(len(cmds) > 0, f'{name}: got commands'):
                continue
            sp = 1 if cx > W / 2 else -1          # expected pan sign
            st = 1 if cy < H / 2 else -1          # expected tilt sign (down = negative)
            ex, ey = (cx - W / 2) / (W / 2), (cy - H / 2) / (H / 2)
            _, p0, t0 = cmds[0]
            check(abs(p0 - first_cmd(ex)) <= 1 and abs(t0 - (-first_cmd(ey))) <= 1,
                  f'{name}: first command {p0:.0f},{t0:.0f} expected {first_cmd(ex)},{-first_cmd(ey)}')
            check(all(p * sp > 0 for _, p, _t in cmds) and all(t * st > 0 for _, _p, t in cmds),
                  f'{name}: pan sign {"+" if sp > 0 else "-"}, tilt sign {"+" if st > 0 else "-"} on every command')
            m_abs = max(max(abs(p), abs(t)) for _, p, t in cmds)
            peak = max(peak, m_abs)
            check(m_abs <= V_MAX, f'{name}: peak |speed| {m_abs:.0f} <= V_MAX {V_MAX}')
            lost()                                   # resets the PID for the next case
            time.sleep(0.4)
        info(f'highest |speed| seen = {peak:.0f}; theoretical ceiling = min(V_MAX={V_MAX}, SPEED={SPEED}) = {min(V_MAX, SPEED)}')
        if V_MAX > SPEED:
            info(f'V_MAX ({V_MAX}) > SPEED ({SPEED}): PID output is capped at 1.0, so the V_MAX clamp never engages')
    finally:
        r.close()


def t3():
    """Auto-zoom: centre gate + hysteresis + autofocus after zoom stop."""
    r = Rig()
    try:
        off_x = W / 2 * (1 + ZOOM_CENTER * 1.6)       # clearly outside the centre gate
        tiny = ZOOM_IN_ENTER * 0.6
        steps = [
            ('tiny box off-centre', off_x, tiny, [], 'zoom stays 0'),
            ('tiny box centred', W / 2, tiny, [('continuouszoommove', str(ZOOM_SPEED))], f'zoom in {ZOOM_SPEED}'),
            ('box between enter/exit (0.05-0.1 %)', W / 2, (ZOOM_IN_ENTER + ZOOM_IN_EXIT) / 2, [], 'still zooming, no new request'),
            ('box past zoom-in exit (>0.1 %)', W / 2, ZOOM_IN_EXIT * 1.5, ZOOM_STOP, 'zoom 0 + autofocus off, on'),
            ('box between 0.1 % and 1.5 %', W / 2, MID, [], 'hold, no request'),
            ('box past zoom-out enter (>1.5 %)', W / 2, ZOOM_OUT_ENTER * 1.3, [('continuouszoommove', str(-ZOOM_SPEED))], f'zoom out {-ZOOM_SPEED}'),
            ('box between 1 % and 1.5 % while zooming out', W / 2, (ZOOM_OUT_EXIT + ZOOM_OUT_ENTER) / 2, [], 'still zooming out, no new request'),
            ('box below zoom-out exit (<1 %)', W / 2, ZOOM_OUT_EXIT * 0.8, ZOOM_STOP, 'zoom 0 + autofocus off, on'),
        ]
        for name, cx, frac, expected, what in steps:
            m = mock.mark()
            target(cx, H / 2, frac, n=4)
            time.sleep(0.25)
            got = za(mock.since(m))
            check(got == expected, f'{name}: {what} (got {got})')
    finally:
        r.close()


def t4():
    """Lost target: stop + search zoom, PID reset on the next target."""
    r = Rig()
    try:
        cx, cy = 0.8 * W, 0.3 * H
        ex, ey = (cx - W / 2) / (W / 2), (cy - H / 2) / (H / 2)
        target(cx, cy, MID, n=10)
        time.sleep(0.15)
        before = pt(mock.since())
        check(len(before) > 0 and (before[-1][1] != 0), 'node is moving before the loss')
        m = mock.mark()
        lost()
        time.sleep(0.4)
        es = mock.since(m)
        cmds = pt(es)
        check(any(p == 0 and t == 0 for _, p, t in cmds), 'lost target -> continuouspantiltmove=0,0')
        check(zoom_vals(es) == [ZOOM_SEARCH], f'lost target -> continuouszoommove={ZOOM_SEARCH} (got {zoom_vals(es)})')
        m = mock.mark()
        target(cx, cy, MID, n=1)
        time.sleep(0.25)
        es = mock.since(m)
        c = pt(es)
        exp_p, exp_t = first_cmd(ex), -first_cmd(ey)
        if check(len(c) == 1, 'target after loss gives a command'):
            check(abs(c[0][1] - exp_p) <= 1 and abs(c[0][2] - exp_t) <= 1,
                  f'PID reset: first command {c[0][1]:.0f},{c[0][2]:.0f} equals a fresh start ({exp_p},{exp_t})')
            info(f'last command before the loss was {before[-1][1]:.0f},{before[-1][2]:.0f} (I-term had built up)')
        info(f'zoom/autofocus after recovery: {za(es)} (search zoom is cancelled when the box is mid-sized)')
    finally:
        r.close()


def t5():
    """Watchdog: 0,0 about TIMEOUT s after the last target; also looks at zoom."""
    r = Rig()
    try:
        # tiny box slightly right of centre, inside the centre gate: pan != 0 and zoom-in is running
        target(0.6 * W, H / 2, ZOOM_IN_ENTER * 0.6, n=5)
        time.sleep(0.15)
        es = mock.since()
        moving = [x for x in pt(es) if x[1] != 0 or x[2] != 0]
        if not check(len(moving) > 0, 'node is moving before the targets stop'):
            return
        t_last = moving[-1][0]
        m = mock.mark()
        ok = wait_for(lambda: any(p == 0 and t == 0 for _, p, t in pt(mock.since(m))), TIMEOUT + 2.0)
        check(ok, 'watchdog sent 0,0')
        if ok:
            t_stop = [x for x in pt(mock.since(m)) if x[1] == 0 and x[2] == 0][0][0]
            dt = t_stop - t_last
            check(TIMEOUT - 0.1 <= dt <= TIMEOUT + 0.4, f'stop came {dt:.2f} s after the last target (expected ~{TIMEOUT} s)')
        time.sleep(1.0)
        zs = zoom_vals(mock.since(m))
        if ZOOM_SPEED in zoom_vals(es) and 0 not in zs:
            info('watchdog does NOT stop the zoom: camera keeps zooming in after targets stop (only pan/tilt is stopped)')
        else:
            info(f'zoom requests after the watchdog: {zs}')
    finally:
        r.close()


def t6():
    """ptz/stop: immediate 0,0 even when idle; zoom stop + autofocus when zooming."""
    r = Rig()
    try:
        m = mock.mark()
        pub_stop.publish(Empty())
        check(wait_for(lambda: len(pt(mock.since(m))) > 0, 1.0), 'idle node: ptz/stop still sends 0,0')
        c = pt(mock.since(m))
        check(all(p == 0 and t == 0 for _, p, t in c), f'... and it is 0,0 ({[(p, t) for _, p, t in c]})')
        time.sleep(0.2)
        info(f'zoom requests on an idle stop: {zoom_vals(mock.since(m))} (none expected: zoom already 0, duplicates are skipped)')

        zoom_cmd(30)
        check(wait_for(lambda: 30 in zoom_vals(mock.since()), 1.0), 'ptz/zoom 30 started a zoom')
        m = mock.mark()
        pub_stop.publish(Empty())
        wait_for(lambda: has_run(za(mock.since(m)), ZOOM_STOP), 1.5)
        es = mock.since(m)
        check(any(p == 0 and t == 0 for _, p, t in pt(es)), 'stop while zooming: 0,0 sent')
        check(has_run(za(es), ZOOM_STOP), f'stop while zooming: zoom 0 + autofocus off, on (got {za(es)})')

        target(0.8 * W, 0.3 * H, MID, n=3)
        m = mock.mark()
        t0 = time.time()
        pub_stop.publish(Empty())
        ok = wait_for(lambda: any(p == 0 and t == 0 for _, p, t in pt(mock.since(m))), 1.0)
        lat = (pt(mock.since(m))[0][0] - t0) if ok else None
        check(ok and lat < 0.5, f'stop while tracking: 0,0 after {lat if lat is None else round(lat, 3)} s')
    finally:
        r.close()


def t7():
    """Sweep ignored while tracking, forwarded after TIMEOUT."""
    r = Rig()
    try:
        target(0.8 * W, 0.3 * H, MID, n=2)             # first target alone: avoids a cross-topic race
        for _ in range(6):
            pub_target.publish(Float64MultiArray(data=box(0.8 * W, 0.3 * H, MID)))
            sweep()
            time.sleep(0.1)
        time.sleep(0.2)
        c = pt(mock.since())
        check(len(c) > 0, 'tracking commands were sent')
        check(not any((p, t) == tuple(SWEEP) for _, p, t in c), 'sweep ignored while tracking')

        time.sleep(TIMEOUT + 0.5)                      # no targets for > TIMEOUT
        m = mock.mark()
        sweep()
        ok = wait_for(lambda: any((p, t) == tuple(SWEEP) for _, p, t in pt(mock.since(m))), 1.0)
        check(ok, f'sweep forwarded after >{TIMEOUT} s without target as {SWEEP[0]},{SWEEP[1]}')
        if ok:
            t_sweep = [x for x in pt(mock.since(m)) if (x[1], x[2]) == tuple(SWEEP)][0][0]
            m2 = mock.mark()
            ok2 = wait_for(lambda: any((p, t) == (0, 0) for _, p, t in pt(mock.since(m2))), TIMEOUT + 1.5)
            if ok2:
                dt = [x for x in pt(mock.since(m2)) if x[1] == 0 and x[2] == 0][0][0] - t_sweep
                check(TIMEOUT - 0.1 <= dt <= TIMEOUT + 0.4, f'watchdog stops a sweep {dt:.2f} s after the last sweep')
            else:
                check(False, 'watchdog stops a sweep after TIMEOUT')
    finally:
        r.close()


def t8():
    """ptz/zoom: sent on change only."""
    r = Rig()
    try:
        def step(v, exp_zoom, exp_af, label):
            m = mock.mark()
            for _ in range(3):
                zoom_cmd(v)
                time.sleep(0.1)
            time.sleep(0.3)
            got = za(mock.since(m))
            exp = [('continuouszoommove', str(exp_zoom))] if exp_zoom is not None else []
            exp += exp_af
            check(got == exp, f'{label}: {got}')

        step(30, 30, [], 'zoom 30 sent once even though published 3x')
        step(30, None, [], 'same speed again -> no request')
        step(-40, -40, [], 'zoom -40 sent once')
        step(-40, None, [], 'same speed again -> no request')
        step(0, 0, [('autofocus', 'off'), ('autofocus', 'on')], 'zoom 0 -> stop + autofocus off, on')
        step(0, None, [], 'zoom 0 again -> no request')
    finally:
        r.close()


def t9():
    """Camera errors: node survives and recovers."""
    r = Rig()
    try:
        target(0.8 * W, 0.3 * H, MID, n=3)
        time.sleep(0.2)
        check(len(pt(mock.since())) >= 3, 'baseline: commands reach the mock')
        for mode, wait in (('500', 1.0), ('drop', 1.0), ('slow', 3.0)):
            mock.mode = mode
            m = mock.mark()
            target(0.8 * W, 0.3 * H, MID, n=4)
            time.sleep(wait)
            check(r.alive(), f'node alive after HTTP failure mode "{mode}"')
            check(len(pt(mock.since(m))) > 0, f'node kept trying to send in mode "{mode}"')
        time.sleep(0.3)
        check(any('PTZ send failed' in l for l in r.out), 'failures were logged as warnings ("PTZ send failed")')
        mock.mode = 'ok'
        m = mock.mark()
        target(0.8 * W, 0.3 * H, MID, n=8)
        time.sleep(0.3)
        good = [x for x in pt(mock.since(m, mode='ok')) if x[1] != 0]
        check(len(good) > 0, f'server recovered: {len(good)} normal commands again')
        check(r.alive(), 'node still alive at the end')
    finally:
        r.close()


def _shutdown(sig, name, strict):
    r = Rig()
    try:
        target(0.8 * W, 0.3 * H, MID, n=5)
        time.sleep(0.15)
        c = pt(mock.since())
        if not (len(c) > 0 and c[-1][1] != 0):
            check(False, f'{name}: node was not moving before the signal')
            return
        m = mock.mark()
        r.proc.send_signal(sig)
        try:
            r.proc.wait(5)
        except subprocess.TimeoutExpired:
            r.proc.kill()
            r.proc.wait()
            (check if strict else lambda c_, s: info(s))(False, f'{name}: process did not exit within 5 s')
            return
        time.sleep(0.2)
        final = pt(mock.since(m))
        ok = len(final) > 0 and final[-1][1] == 0 and final[-1][2] == 0
        if strict:
            check(ok, f'{name}: final 0,0 sent before exit (exit code {r.proc.returncode})')
        elif ok:
            info(f'{name}: final 0,0 sent before exit (exit code {r.proc.returncode})')
        else:
            info(f'{name}: NO final 0,0 (exit code {r.proc.returncode}) - default SIGTERM probably kills the process before finally runs')
    finally:
        r.close()


def t10():
    """Shutdown while moving: final 0,0."""
    _shutdown(signal.SIGINT, 'SIGINT', True)
    _shutdown(signal.SIGTERM, 'SIGTERM', False)


TESTS = {'T1': t1, 'T2': t2, 'T3': t3, 'T4': t4, 'T5': t5, 'T6': t6, 'T7': t7, 'T8': t8, 'T9': t9, 'T10': t10}


def main():
    global TAG
    wanted = [a.upper() for a in sys.argv[1:]] or list(TESTS)
    print(f'mock camera on 127.0.0.1:{PORT}  frame {W}x{H}  V_MAX {V_MAX}  SPEED {SPEED}  TIMEOUT {TIMEOUT}', flush=True)
    try:
        for name in wanted:
            if name not in TESTS:
                print(f'unknown test {name}')
                continue
            TAG = name
            print(f'\n--- {name}: {TESTS[name].__doc__} ---', flush=True)
            try:
                TESTS[name]()
            except Exception as e:      # a crashing test must not stop the rest
                check(False, f'test crashed: {e!r}')
    except KeyboardInterrupt:
        print('\ninterrupted')
    finally:
        server.shutdown()
        ros.destroy_node()
        rclpy.try_shutdown()
    print(f'\n{COUNT["PASS"]} passed, {COUNT["FAIL"]} failed, {COUNT["INFO"]} info')
    sys.exit(1 if COUNT['FAIL'] else 0)


if __name__ == '__main__':
    main()