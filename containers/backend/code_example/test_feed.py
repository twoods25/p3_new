"""probe_v2.py - one RTSP session (video + ONVIF PTZ metadata), clock/rate probe."""
import statistics as st
import time
from datetime import datetime, timezone

import av
from lxml import etree

try:
    from credentials import (CAMERA_IP, CAMERA_USER, CAMERA_PASSWORD,
                             FRAME_WIDTH, FRAME_HEIGHT)
except ImportError:
    from code_example.credentials import (CAMERA_IP, CAMERA_USER, CAMERA_PASSWORD,
                                          FRAME_WIDTH, FRAME_HEIGHT)

DISCARD_S = 5      # report but don't trust the first seconds
DURATION_S = 60    # measured window after the discard
JUMP_S = 5.0       # pts step bigger than this (or negative) = jump
EXTRA_QUERY = ""   # e.g. "&ptz_zoom_coordinate_space=..." (check VAPIX docs for valid value)

URL = (f"rtsp://{CAMERA_USER}:{CAMERA_PASSWORD}@{CAMERA_IP}/axis-media/media.amp"
       f"?videocodec=h264&resolution={FRAME_WIDTH}x{FRAME_HEIGHT}&audio=0"
       f"&ptz=all&ptz_pantilt_coordinate_space=degrees{EXTRA_QUERY}")


def parse_utc(s):
    s = s.strip().rstrip("Z")
    if "." in s:
        head, frac = s.split(".")
        s = f"{head}.{frac[:6].ljust(6, '0')}"
    return datetime.fromisoformat(s).replace(tzinfo=timezone.utc).timestamp()


def parse_ptz(xml: bytes):
    root = etree.fromstring(xml)
    f = lambda n, p: (n.xpath(p) or [None])[0]
    s = f(root, "//*[local-name()='PTZStatus']")
    if s is None:
        return None
    utc_el = f(s, ".//*[local-name()='UtcTime']")
    utc_txt = utc_el.text if utc_el is not None else s.get("UtcTime")
    pt = f(s, ".//*[local-name()='Position']/*[local-name()='PanTilt']")
    zm = f(s, ".//*[local-name()='Position']/*[local-name()='Zoom']")
    mp = f(s, ".//*[local-name()='MoveStatus']/*[local-name()='PanTilt']")
    mz = f(s, ".//*[local-name()='MoveStatus']/*[local-name()='Zoom']")
    return {
        "utc": parse_utc(utc_txt) if utc_txt else None,
        "pan": float(pt.get("x")) if pt is not None else None,
        "tilt": float(pt.get("y")) if pt is not None else None,
        "zoom": float(zm.get("x")) if zm is not None else None,
        "mv_pt": mp.text if mp is not None else None,
        "mv_zoom": mz.text if mz is not None else None,
    }


def main():
    print("opening", URL.replace(CAMERA_PASSWORD, "***"))
    c = av.open(URL, options={"rtsp_transport": "tcp"}, timeout=10)
    vs = c.streams.video[0]
    ds = [s for s in c.streams if s.type == "data"]
    print("streams:", [(s.index, s.type) for s in c.streams])
    if not ds:
        raise SystemExit("no data stream found")

    t0 = time.monotonic()
    last_pts = {}
    first_pts = {}
    c_last = None
    sec_now = -1
    buf = dict(c=[], d_lag=[], v_lag=[], docs=0, frames=0)
    all_c, all_d_lag, all_diff = [], [], []
    n_vpackets = n_frames = n_docs = n_bad = 0
    status_counts = {}
    meas_frames_start = None
    raw = open("probe_meta.xml", "wb")

    def jump_check(name, pts, tw):
        if name in last_pts and not (0 <= pts - last_pts[name] <= JUMP_S):
            tag = " (in discard)" if tw < DISCARD_S else ""
            print(f"!! JUMP {name}: {last_pts[name]:.3f} -> {pts:.3f} at t={tw:.1f}s{tag}")
        first_pts.setdefault(name, pts)
        last_pts[name] = pts

    def report(sec):
        if not buf["c"] and not buf["frames"]:
            return
        spread = (max(buf["c"]) - min(buf["c"])) if buf["c"] else float("nan")
        d = st.median(buf["d_lag"]) if buf["d_lag"] else float("nan")
        v = st.median(buf["v_lag"]) if buf["v_lag"] else float("nan")
        tag = " [discard]" if sec < DISCARD_S else ""
        print(f"t={sec:3d}{tag} docs={buf['docs']:3d} frames={buf['frames']:3d} "
              f"c_spread={spread*1e3:7.2f}ms host-cam={d:+.3f}s "
              f"vid_lag={v:+.3f}s diff(vid-data)={(v-d)*1e3:+.1f}ms")
        for k in buf:
            buf[k] = [] if isinstance(buf[k], list) else 0

    try:
        for pkt in c.demux(vs, *ds):
            tw = time.monotonic() - t0
            if tw > DISCARD_S + DURATION_S:
                break
            if int(tw) != sec_now:
                report(sec_now)
                sec_now = int(tw)
            if pkt.pts is None or pkt.size == 0:
                continue
            host = time.time()
            pts = float(pkt.pts * pkt.time_base)

            if pkt.stream.index == vs.index:
                n_vpackets += 1
                jump_check("video", pts, tw)
                for fr in pkt.decode():
                    n_frames += 1
                    buf["frames"] += 1
                    if tw >= DISCARD_S and meas_frames_start is None:
                        meas_frames_start = (tw, n_frames)
                    vpts = float(fr.pts * fr.time_base)
                    if c_last is not None:
                        buf["v_lag"].append(host - (vpts + c_last))
            else:
                data = bytes(pkt)
                raw.write(data + b"\n")
                n_docs += 1
                buf["docs"] += 1
                jump_check("data", pts, tw)
                try:
                    p = parse_ptz(data)
                except Exception:
                    n_bad += 1
                    continue
                if p is None:
                    n_bad += 1
                    continue
                key = (p["mv_pt"], p["mv_zoom"])
                status_counts[key] = status_counts.get(key, 0) + 1
                if p["utc"] is not None:
                    c_last = p["utc"] - pts
                    buf["c"].append(c_last)
                    buf["d_lag"].append(host - p["utc"])
                    if tw >= DISCARD_S:
                        all_c.append(c_last)
                        all_d_lag.append(host - p["utc"])
    except KeyboardInterrupt:
        pass
    finally:
        report(sec_now)
        raw.close()

    print("\n=== summary ===")
    print("first pts:", {k: round(v, 3) for k, v in first_pts.items()})
    print(f"video packets={n_vpackets} decoded frames={n_frames} data docs={n_docs} unparsed={n_bad}")
    if meas_frames_start:
        t_s, f_s = meas_frames_start
        t_e = time.monotonic() - t0
        print(f"decoded fps over measured window: {(n_frames - f_s) / (t_e - t_s):.2f}")
    if all_c:
        print(f"c: median={st.median(all_c):.6f}  total spread={(max(all_c)-min(all_c))*1e3:.2f} ms")
        print(f"host - camera UTC: median={st.median(all_d_lag):+.3f}s (includes network latency)")
    print("move status (pan/tilt, zoom) counts:", status_counts)


if __name__ == "__main__":
    main()