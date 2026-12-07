"""summarize.py: prints the results from <label>_sent.csv, _frames.csv, _tracks.csv. Stdlib only.

  python summarize.py                 looks for *_frames.csv in the current folder
  python summarize.py path/to/folder  looks there
  python summarize.py path/to/T1      uses T1_sent.csv, T1_frames.csv, T1_tracks.csv
"""
import csv, glob, os, statistics as st, sys

arg = sys.argv[1] if len(sys.argv) > 1 else os.path.dirname(os.path.abspath(__file__))
if os.path.isdir(arg):
    found = sorted(glob.glob(os.path.join(arg, '*_frames.csv')))
    if not found:
        sys.exit(f'no *_frames.csv in {os.path.abspath(arg)}')
    prefix = found[-1][:-len('_frames.csv')]
else:
    prefix = arg
print('using', prefix + '_*.csv')


def load(name):
    path = prefix + name
    if not os.path.exists(path):
        sys.exit(f'missing file: {path}')
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


sent, fr, tr = load('_sent.csv'), load('_frames.csv'), load('_tracks.csv')
FPS, WARM = 50.0, 15.0
n_sent = len(sent)
print(f'sent {n_sent}   detector outputs {len(fr)}   track rows {len(tr)}')


def ms(rows, key):
    v = [float(r[key]) for r in rows if r[key] != '']
    return v


def mstd(v):
    return f'{st.mean(v):.1f} +- {st.pstdev(v):.2f}' if v else 'n/a'


# corrupt: unknown stamp, det_id not increasing, box outside the image, same frame twice
bad, last = set(), 0
seen = {}
for r in fr:
    d, i = int(r['det_id']), int(r['frame_idx'])
    if i < 0 or d <= last or i in seen:
        bad.add(d)
    last = d
    seen[i] = d
for r in tr:
    x1, y1, x2, y2 = (float(r[k]) for k in ('x1', 'y1', 'x2', 'y2'))
    if x1 < 0 or y1 < 0 or x2 > 1920 or y2 > 1080 or x2 <= x1 or y2 <= y1:
        bad.add(int(r['det_id']))

warm = int(WARM * FPS)
use = [r for r in fr if int(r['frame_idx']) >= warm]
sent_use = [r for r in sent if int(r['frame_idx']) >= warm]
dur = len(sent_use) / FPS
print(f'\n--- all frames after the first {WARM:.0f} s warmup ---')
print(f'sent {len(sent_use)}   output {len(use)}   skipped {len(sent_use) - len(use)}   '
      f'corrupt (whole run) {len(bad)}')
print(f'output rate     {len(use) / dur:.1f} FPS   (output/sent {len(use) / len(sent_use):.2f})')
print(f'proc_ms         {mstd(ms(use, "proc_ms"))}   max {max(ms(use, "proc_ms"), default=0):.1f}')
print(f'interval_ms     {mstd(ms(use, "interval_ms"))}')
print(f'latency_ms      {mstd(ms(use, "latency_ms"))}')
with_t = sum(1 for r in use if int(r['n_tracks']) > 0)
print(f'outputs with a track: {with_t}/{len(use)}   unique track ids: '
      f'{len({r["track_id"] for r in tr if int(r["frame_idx"]) >= warm})}')
confs = [float(r['conf']) for r in tr if int(r['frame_idx']) >= warm]
if confs:
    print(f'track conf mean {st.mean(confs):.2f}  min {min(confs):.2f}')

print('\n--- per 5 s block (find where the drone is / is not) ---')
print('block      sent  out  rate   proc_ms  with_track')
blk = int(5 * FPS)
for s in range(0, n_sent, blk):
    s_n = sum(1 for r in sent if s <= int(r['frame_idx']) < s + blk)
    o = [r for r in fr if s <= int(r['frame_idx']) < s + blk]
    p = ms(o, 'proc_ms')
    wt = sum(1 for r in o if int(r['n_tracks']) > 0)
    print(f'{s // FPS:3.0f}-{(s + blk) // FPS:3.0f} s  {s_n:4d} {len(o):4d} '
          f'{len(o) / (s_n / FPS):5.1f}  {st.mean(p) if p else 0:7.1f}  {wt}/{len(o)}')