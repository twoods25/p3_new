"""MT-7 lock test with the real camera: prints the numbers for one case from its recording.

Each case is recorded on its own (Record before, Stop after). Usage, on the host:
    python3 tests/mt7_analyse.py recordings/2026-12-08_10-00-00.json
Reads the recording's log (one row per frame) and lock_node's lines in `docker logs ros2`.
"""
import json
import math
import re
import subprocess
import sys

rows = [json.loads(line) for line in open(sys.argv[1])]
t0, t1 = rows[0]['frame_stamp'], rows[-1]['frame_stamp']
centre = lambda b: ((b[0] + b[2]) / 2, (b[1] + b[3]) / 2)

# 1. how close the green box (lock) is to the YOLO box, in frames where both are there
both = [math.dist(centre(r['box']), centre(r['target'][:4])) for r in rows if r['box'] and r['target']]
locked = sum(1 for r in rows if r['target'])
print(f'{len(rows)} frames, {t1 - t0:.1f} s; lock box in {locked} frames ({100 * locked / len(rows):.0f} %)')
if both:
    both.sort()
    near = sum(d < 20 for d in both)
    print(f'lock box vs YOLO box: median {both[len(both) // 2]:.1f} px, '
          f'within 20 px in {100 * near / len(both):.0f} % of {len(both)} frames')

# 2. the largest jump of the YOLO box between two frames (did the case really test >= 60 px?)
jumps = [math.dist(centre(a['box']), centre(b['box'])) for a, b in zip(rows, rows[1:]) if a['box'] and b['box']]
if jumps:
    print(f'largest jump between two frames: {max(jumps):.0f} px')

# 3. gaps: frames without a YOLO box, with the time from the last detection
gap_start = None
for a, b in zip(rows, rows[1:]):
    if a['box'] and not b['box']:
        gap_start = a['frame_stamp']
    if gap_start and b['box']:
        print(f'gap of {b["frame_stamp"] - gap_start:.2f} s at {gap_start - t0:.1f} s')
        gap_start = None

# 4. what lock_node said during the recording (search, found again, released)
log = subprocess.run(['docker', 'logs', 'ros2'], capture_output=True, text=True).stdout.splitlines()
for line in log:
    m = re.search(r'\[lock_node\]: (lock \d+.*|lost.*|found again|released)', line)
    s = re.search(r'\[(\d{10}\.\d+)\]', line)
    if m and s and t0 - 1 <= float(s.group(1)) <= t1 + 12:
        print(f'lock_node at {float(s.group(1)) - t0:5.1f} s: {m.group(1)}')
