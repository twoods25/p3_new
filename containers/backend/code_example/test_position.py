"""Black box-test af position_node med det fulde brev.

Testen er "kameraet": for hver testcase skriver den et brev (kameraets svar) i
/fakecam/axis-cgi/com/ptz.cgi, lytter på /camera/position og tjekker svaret.

Kør inde i pos_test-containeren:
    python3 /fakecam/test_position.py
"""
import math
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

LETTER_FILE = '/fakecam/axis-cgi/com/ptz.cgi'
TOL = 1e-6        # tal skal gå uændret igennem, så næsten ingen tolerance
POLL = 0.2        # position_node spørger hvert 0,2 s
LISTEN = 1.5      # så længe lytter vi efter svar pr. testcase


def full_letter(pan='30.0000', tilt='-20.0000', zoom='1', nl='\n', drop=None, order=None):
    """Kameraets fulde svar på query=position. drop = en linje der skal mangle."""
    lines = {'pan': pan, 'tilt': tilt, 'zoom': zoom, 'iris': '1000', 'focus': '5000',
             'brightness': '4999', 'autofocus': 'on', 'autoiris': 'on'}
    keys = order or list(lines)
    return ''.join(f'{k}={lines[k]}{nl}' for k in keys if k != drop)


# (navn, brev, forventet [pan, tilt, zoom, heading] eller None = ingen besked må komme)
CASES = [
    ('F1  fuldt brev',               full_letter(),                                   [30, -20, 1, 30]),
    ('F2  negativ pan -> heading',   full_letter(pan='-45.5000'),                     [-45.5, -20, 1, 314.5]),
    ('F3  pan -180',                 full_letter(pan='-180.0000', tilt='0.0000'),     [-180, 0, 1, 180]),
    ('F4  pan +180',                 full_letter(pan='180.0000', tilt='0.0000'),      [180, 0, 1, 180]),
    ('F5  4 decimaler + maks zoom',  full_letter(pan='12.3456', tilt='-5.6789', zoom='9999'), [12.3456, -5.6789, 9999, 12.3456]),
    ('F6  Windows-linjeskift \\r\\n', full_letter(nl='\r\n'),                          [30, -20, 1, 30]),
    ('F7  anden rækkefølge',         full_letter(order=['zoom', 'autofocus', 'tilt', 'iris', 'pan', 'focus', 'brightness', 'autoiris']),
                                                                                       [30, -20, 1, 30]),
    ('F8  mangler tilt',             full_letter(drop='tilt'),                        None),
    ('F9  pan er vrøvl',             full_letter(pan='abc'),                          None),
    ('F10 tomt brev',                '',                                              None),
    ('F11 godt brev igen',           full_letter(pan='5.0000', tilt='-1.0000'),       [5, -1, 1, 5]),
]


class Tester(Node):
    def __init__(self):
        super().__init__('position_tester')
        self.msgs = []    # (modtaget-tid, data)
        self.create_subscription(Float64MultiArray, 'camera/position',
                                 lambda m: self.msgs.append((time.time(), list(m.data))), 10)

    def listen(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def node_alive(self):
        return 'position_node' in self.get_node_names()


def write_letter(text):
    with open(LETTER_FILE, 'w', newline='') as f:   # newline='' så \r\n bliver skrevet som det står
        f.write(text)


def run_case(t, letter, expected):
    write_letter(letter)
    written = time.time()
    t.msgs.clear()
    t.listen(LISTEN)
    # kun beskeder fra en forespørgsel EFTER brevet blev skrevet tæller
    fresh = [d for _, d in t.msgs if d[4] > written + POLL]
    if not t.node_alive():
        return False, 'position_node er død (se terminal A)'
    if expected is None:
        return (not fresh), f'{len(fresh)} beskeder kom, men der måtte ingen komme' if fresh else 'ingen besked, som forventet'
    if not fresh:
        return False, 'ingen besked kom'
    got = fresh[-1][:4]
    ok = all(math.isclose(g, e, abs_tol=TOL) for g, e in zip(got, expected))
    return ok, f'fik {got}' + ('' if ok else f', forventede {expected}')


def run_timing(t):
    write_letter(full_letter())
    t.listen(1.0)
    t.msgs.clear()
    t.listen(3.0)
    rate = len(t.msgs) / 3.0
    age = max(abs(rx - d[4]) for rx, d in t.msgs) if t.msgs else float('inf')
    return [('F12 rate ~5 Hz', abs(rate - 5) <= 0.5, f'{rate:.2f} Hz'),
            ('F13 stamp er "nu"', age < 0.5, f'største forskel {age:.3f} s')]


def main():
    rclpy.init()
    t = Tester()
    t.listen(2.0)    # giv ROS tid til at finde position_node
    if not t.node_alive():
        print('FAIL  position_node kører ikke: den er ikke startet, eller den er død. Se terminal A.')
        return 2
    results = [(name, *run_case(t, letter, exp)) for name, letter, exp in CASES]
    if t.node_alive():
        results += run_timing(t)
    write_letter(full_letter())   # efterlad et gyldigt brev
    print()
    for name, ok, info in results:
        print(f'{"PASS" if ok else "FAIL"}  {name:30s} {info}')
    passed = sum(ok for _, ok, _ in results)
    print(f'\n{passed}/{len(results)} bestået')
    t.destroy_node()
    rclpy.shutdown()
    return 0 if passed == len(results) else 1


if __name__ == '__main__':
    sys.exit(main())
