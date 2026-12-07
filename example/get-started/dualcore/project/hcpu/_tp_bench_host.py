"""Host side of the touchpad -> computer cursor latency bench (tp_bench.c).

Flash a build with TP_LATENCY_BENCH 1, keep the watch connected to THIS computer
as its BLE mouse, screen on, and do not touch the computer's mouse/trackpad.
This script reads the watch log (UART) and samples the cursor at ~1 kHz, then
lines every "TPB stroke N start/end" log up with what the cursor did:

  latency  = first cursor move after the stroke-start log line arrived
  gaps     = intervals between cursor updates while the stroke runs
             (a steady 15 ms link gives ~15 ms; long gaps = visible stutter)

usage: python _tp_bench_host.py [--port COM6] [--baud 1000000] [--secs 60]
"""
import argparse
import ctypes
import re
import statistics
import threading
import time
from ctypes import wintypes

import serial

ap = argparse.ArgumentParser()
ap.add_argument("--port", default="COM6")
ap.add_argument("--baud", type=int, default=1000000)
ap.add_argument("--secs", type=float, default=60.0)
ap.add_argument("--log", default="_tp_bench_watch.log")
args = ap.parse_args()

user32 = ctypes.WinDLL("user32")
winmm = ctypes.WinDLL("winmm")
winmm.timeBeginPeriod(1)

cursor = []  # (t, x, y) on change
lines = []   # (t, text)
stop = threading.Event()


def sample_cursor():
    pt = wintypes.POINT()
    last = None
    while not stop.is_set():
        user32.GetCursorPos(ctypes.byref(pt))
        p = (pt.x, pt.y)
        if p != last:
            cursor.append((time.perf_counter(), pt.x, pt.y))
            last = p
        time.sleep(0.0005)


def read_log():
    with serial.Serial(args.port, args.baud, timeout=0.05) as s, open(args.log, "w", encoding="utf-8") as f:
        buf = b""
        while not stop.is_set():
            chunk = s.read(4096)
            if not chunk:
                continue
            now = time.perf_counter()
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                text = raw.decode("utf-8", "replace").rstrip("\r")
                lines.append((now, text))
                f.write("%.4f %s\n" % (now, text))


t_cur = threading.Thread(target=sample_cursor, daemon=True)
t_log = threading.Thread(target=read_log, daemon=True)
t_cur.start()
t_log.start()
t0 = time.perf_counter()
print("sampling %.0f s on %s ... (keep hands off the computer mouse)" % (args.secs, args.port))
done_at = None
while time.perf_counter() - t0 < args.secs:
    time.sleep(0.2)
    if done_at is None and any("TPB done" in l for _, l in lines):
        done_at = time.perf_counter()
    if done_at and time.perf_counter() - done_at > 1.0:
        break
stop.set()
t_cur.join(1)
t_log.join(1)
winmm.timeEndPeriod(1)

for t, l in lines:
    if "TPB" in l and "stroke" not in l:
        print("watch:", l[l.find("TPB"):])

starts = [(t, int(m.group(1))) for t, l in lines for m in [re.search(r"TPB stroke (\d+) start", l)] if m]
ends = {int(m.group(1)): (t, l[l.find("TPB"):]) for t, l in lines for m in [re.search(r"TPB stroke (\d+) end", l)] if m}
if not starts:
    # No watch log (the log UART may not be wired to this host): cut the strokes
    # out of the cursor trace itself - bursts of motion split by >= 300 ms idle.
    # "latency" is then unknowable; report burst length instead: the finger moves
    # for TPB_STROKE_MS (800 ms), so a longer burst = reports arriving late.
    bursts, cur = [], []
    for c in cursor:
        if cur and c[0] - cur[-1][0] > 0.3:
            bursts.append(cur)
            cur = []
        cur.append(c)
    if cur:
        bursts.append(cur)
    bursts = [b for b in bursts if len(b) > 5]
    if not bursts:
        print("no watch log and no cursor motion - bench not running (computer link? screen?)")
        raise SystemExit(1)
    print("no watch log; %d motion bursts from the cursor trace (finger moves 800 ms each)" % len(bursts))
    print("\nburst  length   updates  gap_med  gap_p95  gap_max  dx")
    all_gaps = []
    for i, b in enumerate(bursts):
        ts = [c[0] for c in b]
        gaps = [(y - x) * 1000 for x, y in zip(ts, ts[1:])]
        all_gaps += gaps
        g = sorted(gaps)
        print("%5d  %6.0f ms  %6d  %6.1f   %6.1f   %6.1f   %5d" % (i, (ts[-1] - ts[0]) * 1000, len(b),
              statistics.median(g), g[int(len(g) * 0.95)], g[-1], b[-1][1] - b[0][1]))
    g = sorted(all_gaps)
    print("\nall bursts: update gap median %.1f / p95 %.1f / max %.1f ms, gaps>50ms: %d of %d"
          % (statistics.median(g), g[int(len(g) * 0.95)], g[-1], sum(1 for x in g if x > 50), len(g)))
    raise SystemExit(0)

print("\nstroke  latency  updates  gap_med  gap_p95  gap_max  dx     watch counters")
all_lat, all_gaps = [], []
for t_start, n in starts:
    t_end = ends.get(n, (t_start + 1.0, ""))[0]
    seg = [c for c in cursor if t_start <= c[0] <= t_end + 0.3]
    first = next((c for c in seg), None)
    lat = (first[0] - t_start) * 1000 if first else float("nan")
    ts = [c[0] for c in seg]
    gaps = [(b - a) * 1000 for a, b in zip(ts, ts[1:])]
    dx = (seg[-1][1] - seg[0][1]) if len(seg) > 1 else 0
    if first:
        all_lat.append(lat)
    all_gaps += gaps
    g = sorted(gaps)
    med = statistics.median(g) if g else float("nan")
    p95 = g[int(len(g) * 0.95)] if g else float("nan")
    mx = g[-1] if g else float("nan")
    cnt = ends.get(n, (0, ""))[1].replace("TPB stroke %d end " % n, "")
    print("%5d  %6.1f ms  %6d  %6.1f   %6.1f   %6.1f   %5d  %s" % (n, lat, len(seg), med, p95, mx, dx, cnt))

if all_gaps:
    g = sorted(all_gaps)
    print("\nall strokes: latency median %.1f ms (max %.1f), update gap median %.1f / p95 %.1f / max %.1f ms, gaps>50ms: %d"
          % (statistics.median(all_lat), max(all_lat), statistics.median(g), g[int(len(g) * 0.95)], g[-1],
             sum(1 for x in g if x > 50)))
print("watch log saved to", args.log)
