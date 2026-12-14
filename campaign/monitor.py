"""Watch a running campaign: one line per finished run in <out>/monitor.log, with warnings.

Per run: release(s) (count, time after the start, early?), how Follow ended (the driver's line),
motion-server problems in the log (halt, stall, NOT_FOUND, UNREACHABLE, stream errors), the
largest turn of the gripper away from its orientation at the scenario start (HOLD: should stay
small), joint 7's range. A run gets "⚠" when it has no or an early release, arrives late, Follow
ended abnormally, the log shows a problem or the gripper turned more than 10° in HOLD.

    python3 monitor.py <out>          # loops; Ctrl+C ends
    python3 monitor.py <out> --once   # checks what is there and ends
"""
import glob
import math
import os
import re
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze import metrics  # noqa: E402

FOLDER = sys.argv[1] if len(sys.argv) > 1 else '.'
ONCE = '--once' in sys.argv[2:]
OUT = os.path.join(FOLDER, 'monitor.log')
HOLDING = 'outside the workspace, holding'  # normal: Follow waits at the box edge
PROBLEMS = re.compile(r'halted|UNREACHABLE|NOT_FOUND|not updated|TCP moved|nobody listens|'
                      r'Cartesian stream|stalled|keeps failing|INVALID|' + HOLDING)
NO_RELEASE_EXPECTED = ('W1_abort',)


def quat_angle(a, b):
    d = abs(float(np.dot(a, b)) / (np.linalg.norm(a) * np.linalg.norm(b)))
    return math.degrees(2.0 * math.acos(min(1.0, d)))


def check(npz):
    tag = os.path.basename(npz)[:-4]
    log = os.path.join(FOLDER, 'logs', tag + '.log')
    text = open(log, errors='replace').read() if os.path.exists(log) else ''
    m = metrics(npz)
    d = np.load(npz, allow_pickle=True)
    warn = []
    scen = next((s for s in NO_RELEASE_EXPECTED if s in tag), None)
    releases = len(re.findall(r'release signal sent', text))
    if not m['released'] and not scen:
        warn.append('NO RELEASE')
    if m['released'] and scen:
        warn.append('released in an abort')
    if m.get('early'):
        warn.append('EARLY release')
    if m['arrival'] > 1.0:
        warn.append(f"late arrival {m['arrival']:.1f} s")
    wait = re.findall(r'Follow streams \(([0-9.]+) s', text)
    ended = re.findall(r'Follow ended \(([^)]*)\)', text)
    if ended and 'cancelled' not in ended[-1]:
        warn.append(f'Follow ended: {ended[-1]}')
    probs = sorted({p.group(0) for p in PROBLEMS.finditer(text)} - {HOLDING})
    if probs:
        warn.append('log: ' + ', '.join(probs))
    turn = math.nan
    tcp = d['tcp']
    if tcp.ndim == 2 and tcp.shape[1] >= 8 and len(tcp) > 10:
        evs = [(float(s), str(n), float(t)) for s, n, t in d['events']]
        t0 = float(np.median([s - t for s, _, t in evs])) if evs else tcp[0, 0]
        k = np.nonzero(tcp[:, 0] >= t0)[0]
        if k.size:
            ref = tcp[k[0], 4:8]
            turn = max(quat_angle(ref, q) for q in tcp[k[0]:, 4:8])
            if 'orientation_mode:=full' not in text and 'N4_present_turn' not in tag and turn > 10:
                warn.append(f'gripper turned {turn:.0f} deg in HOLD')
    j7 = d['joint7'] if 'joint7' in d.files else np.zeros((0, 2))
    j7r = math.degrees(np.ptp(j7[:, 1])) if len(j7) else math.nan
    rel = f"{m['t_release']:.2f} s" if not math.isnan(m['t_release']) else '–'
    line = (f"{time.strftime('%H:%M')} {tag:34s} release {rel:7s} ({releases}x)  "
            f"arrival {m['arrival']:.2f} s  stream wait {wait[-1] if wait else '–'} s  "
            f"false stops {m['false_stops']}  "
            f'gripper turn max {turn:4.0f} deg  joint7 range {j7r:4.0f} deg  '
            + ('⚠ ' + '; '.join(warn) if warn else 'ok'))
    return line


def main():
    done = set()
    if os.path.exists(OUT):
        done = {ln.split()[1] for ln in open(OUT) if len(ln.split()) > 1}
    while True:
        for npz in sorted(glob.glob(os.path.join(FOLDER, 'runs', '*.npz')), key=os.path.getmtime):
            tag = os.path.basename(npz)[:-4]
            if tag in done or (not ONCE and time.time() - os.path.getmtime(npz) < 15):
                continue
            try:
                line = check(npz)
            except Exception as e:  # a broken run is a finding too
                line = f"{time.strftime('%H:%M')} {tag:34s} ⚠ could not check: {e}"
            with open(OUT, 'a') as f:
                f.write(line + '\n')
            done.add(tag)
        if ONCE:
            return
        time.sleep(30)


if __name__ == '__main__':
    main()
