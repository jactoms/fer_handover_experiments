"""Metrics per run and a comparison table of campaigns recorded by run.sh.

Per run (<out>/runs/<name>_<scenario>_<seed>.npz, recorded by probe.py; times in the ROS clock):
  released    a release signal was sent
  early       the release came before the hand moved on to another position (a pause, a hesitation
              or a pull-back, not its last presentation), or in the first 0.5 s of that move
  early_short of those, the ones in a pause shorter than 1.5 s
  t_release   s, release after the scenario start (the driver's log line if it ended Follow at the
              release, otherwise the recorded release signal)
  arrival     s, from the first 'present' event until the gripper is within 5 cm of its goal point
              (hand + 0.10 m in z; in FULL the turned offset is ignored, a few mm)
  false_stops target stops (mode 1) while the true hand was not moving away from the robot (+x)
  swing       m, largest gripper-goal distance after the gripper reached the hand at its last stop,
              until the release (or withdraw)
  back        s, from the hand's last 'present' (it came back) until the gripper is within 5 cm
              again (scenarios with more than one 'present')
  withdraw    m, how far the gripper moves in the 2 s after the 'withdraw' event, only when Follow
              still ran then (no release before, or a *_cont campaign)

    python3 analyze.py <out>/runs [name1,name2,...]

The names select and order the campaigns to compare (default: all found). Prints the table and
writes results.csv and RESULTS_TABLE.md in the current folder.
"""
import csv
import glob
import math
import os
import re
import sys

import numpy as np

OFFSET = np.array([0.0, 0.0, 0.10])
SHORT_PAUSE = 1.5  # s: a pause this short is a hesitation, not a handover
MOVE_ON = 0.5      # s into the next reach a release still counts as early
NEAR = 0.05


def driver_release(path):
    """Release time after the scenario start from the driver's log line, or None."""
    log = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(path))), 'logs',
                       os.path.basename(path)[:-4] + '.log')
    if not os.path.exists(log):
        return None
    m = re.search(r'release signal \(\w+\) ([0-9.]+) s after the scenario start', open(log).read())
    return float(m.group(1)) if m else None


def metrics(path, cont=False):
    d = np.load(path, allow_pickle=True)
    hand, tcp, state = d['hand'], d['tcp'], d['state']
    # The probe may connect after the first events: the scenario start is the stamp minus the
    # event's scenario time (to within one hand tick), from any event it got.
    evs = [(float(stamp), str(name), float(t)) for stamp, name, t in d['events']]
    events = {name: stamp for stamp, name, _ in evs}
    t0 = float(np.median([stamp - t for stamp, _, t in evs])) if evs else None
    presents = [stamp for stamp, name, _ in evs if name == 'present']
    first_present = min(presents) if presents else None
    rel = driver_release(path)
    if rel is not None and t0 is not None:
        release = [t0 + rel]
    else:
        release = [float(r) for r in d['release']]
    out = {'released': bool(release), 'early': False, 'early_short': False, 't_release': math.nan,
           'arrival': math.nan,
           'back': math.nan,
           'false_stops': 0, 'swing': math.nan, 'withdraw': math.nan}
    if t0 is None or len(hand) < 10 or len(tcp) < 10:
        out['error'] = 'incomplete'
        return out
    if release:
        out['t_release'] = release[0] - t0
        # Early: in a short pause (< SHORT_PAUSE) after which the hand reaches on, or in the first
        # MOVE_ON s of that next reach (a minimum-jerk reach starts so slowly that the hand still
        # looks still there).
        ordered = sorted(evs)
        presents_before = [stamp for stamp, name, _ in ordered
                           if name == 'present' and stamp <= release[0]]
        if presents_before:
            p = presents_before[-1]
            nxt = [(stamp, name) for stamp, name, _ in ordered if stamp > p]
            out['early'] = bool(nxt and nxt[0][1] == 'reach' and release[0] < nxt[0][0] + MOVE_ON)
            out['early_short'] = bool(out['early'] and nxt[0][0] - p < SHORT_PAUSE)
    # goal point at the gripper's sample times
    goal = np.stack([np.interp(tcp[:, 0], hand[:, 0], hand[:, i]) for i in (1, 2, 3)], 1) + OFFSET
    dist = np.linalg.norm(tcp[:, 1:4] - goal, axis=1)
    t = tcp[:, 0]
    t_present = first_present
    t_withdraw = events.get('withdraw', math.inf)
    t_stop = min(release[0] if release else math.inf, t_withdraw)
    if t_present is not None:
        after = np.nonzero((t >= t_present) & (dist < NEAR))[0]
        if after.size:
            out['arrival'] = t[after[0]] - t_present
        # swing: after the gripper reached the hand at its last stop (the handover position)
        last = np.nonzero((t >= max(presents)) & (dist < NEAR))[0]
        if last.size:
            window = (t >= t[last[0]]) & (t <= t_stop)
            if window.any():
                out['swing'] = float(dist[window].max())
    if len(state):
        mode = state[:, 1]
        starts = np.nonzero((mode[1:] == 1) & (mode[:-1] != 1))[0] + 1
        # A stop is false when the true hand was not moving away from the robot (+x, the person's
        # direction) in the 0.2 s before it.

        def away_speed(ts):
            i0, i1 = np.searchsorted(hand[:, 0], [ts - 0.2, ts])
            if i1 - i0 < 2:
                return 0.0
            return (hand[i1 - 1, 1] - hand[i0, 1]) / max(hand[i1 - 1, 0] - hand[i0, 0], 1e-6)
        out['false_stops'] = int(sum(away_speed(state[i, 0]) < 0.05 for i in starts))
    if presents and len(presents) > 1:
        # back: from the last 'present' (the hand came back) until the gripper is near again
        later = np.nonzero((t >= max(presents)) & (dist < NEAR))[0]
        if later.size:
            out['back'] = t[later[0]] - max(presents)
    if t_withdraw < math.inf and (cont or not (release and release[0] < t_withdraw)):
        w = (t >= t_withdraw) & (t <= t_withdraw + 2.0)
        if w.any():
            p0 = tcp[np.argmin(np.abs(t - t_withdraw)), 1:4]
            out['withdraw'] = float(np.linalg.norm(tcp[w, 1:4] - p0, axis=1).max())
    return out


def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    folder = sys.argv[1]
    # optional: the versions to compare, comma-separated (e.g. before,after); default all found
    only = set(sys.argv[2].split(',')) if len(sys.argv) > 2 else set()
    rows = []
    for path in sorted(glob.glob(os.path.join(folder, '*.npz'))):
        name = os.path.basename(path)[:-4]
        # <version>_<scenario>_<seed>: the scenario names start with a capital letter and a digit
        m = re.match(r'(.+?)_([A-Z][0-9]_.+)_([0-9]+)$', name)
        if not m:
            continue
        version, scenario, seed = m.group(1), m.group(2), m.group(3)
        if only and version not in only:
            continue
        rows.append({'version': version, 'scenario': scenario, 'seed': int(seed),
                     **metrics(path, cont=version.endswith('_cont'))})
    with open('results.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=sorted({k for r in rows for k in r}))
        w.writeheader()
        w.writerows(rows)

    def agg(version, scenario, key):
        vals = [r[key] for r in rows if r['version'] == version and r['scenario'] == scenario]
        if key == 'released':
            return f'{sum(vals)}/{len(vals)}' if vals else '–'
        if key in ('false_stops', 'early', 'early_short'):
            return str(sum(vals)) if vals else '–'
        vals = [v for v in vals if not math.isnan(v)]
        if not vals:
            return '–'
        scale, unit = (1000.0, '') if key in ('swing', 'withdraw') else (1.0, '')
        return f'{np.mean(vals) * scale:.0f}' if scale > 1 else f'{np.mean(vals):.2f}'

    keys = [('released', 'released'), ('early', 'early release'),
            ('early_short', 'of them short pause'),
            ('t_release', 'release s'),
            ('arrival', 'arrival s'), ('back', 'back s'),
            ('false_stops', 'false stops'), ('swing', 'swing mm'), ('withdraw', 'withdraw mm')]
    scenarios = sorted({r['scenario'] for r in rows})
    order = sys.argv[2].split(',') if len(sys.argv) > 2 else []
    present = [v for v in order if any(r['version'] == v for r in rows)]
    present += sorted({r['version'] for r in rows} - set(present))
    head = '| Scenario | ' + ' | '.join(n for _, n in keys) + ' |'
    lines = [head, '|' + '---|' * (len(keys) + 1)]
    for s in scenarios:
        cells = [' / '.join(agg(v, s, k) for v in present) for k, _ in keys]
        lines.append(f'| {s} | ' + ' | '.join(cells) + ' |')
    # all scenarios: counts and medians, each under its own column

    def total(v, key):
        sel = [r for r in rows if r['version'] == v]
        if key == 'released':
            return f"{sum(r['released'] for r in sel)}/{len(sel)}"
        if key in ('false_stops', 'early', 'early_short'):
            return str(sum(r[key] for r in sel))
        vals = [r[key] for r in sel if not math.isnan(r[key])]
        if not vals:
            return '–'
        if key in ('swing', 'withdraw'):
            return f'{np.median(vals) * 1000.0:.0f}'
        return f'{np.median(vals):.2f}'
    cells = [' / '.join(total(v, k) for v in present) for k, _ in keys]
    lines.append('| **all** | ' + ' | '.join(cells) + ' |')
    lines.insert(0, 'Each cell: ' + ' / '.join(present) + ' (mean of the seeds; all: counts, '
                 'medians)\n')
    text = '\n'.join(lines)
    open('RESULTS_TABLE.md', 'w').write(text + '\n')
    print(text)
    bad = [r for r in rows if r.get('error')]
    if bad:
        print('incomplete runs:', [(r['version'], r['scenario'], r['seed']) for r in bad])


if __name__ == '__main__':
    main()
