"""Compare campaigns at the hand's last stop: arrival, overshoot, settling, release, smoothness.

For parameter sweeps (one campaign per value). Per run, at the hand's last stop (the handover
position): lag (gripper-goal distance when the hand stops), arrival (first time within 2 cm of
the goal after the stop), overshoot (furthest the gripper passes the goal along its approach
direction in the 1.5 s after arrival; lag behind the goal does not count),
settle (time after the stop until the gripper stays within 10 mm for 0.3 s), plus release time
and false stops from analyze.py, the gripper's peak speed and acceleration (from 40 ms
windows, so sample noise does not inflate them), and from motion_table.py the commanded joint jerk
(RMS) and the measured torque rate (99th percentile). Prints a markdown table, mean of the seeds.

    python3 sweep_table.py <out>/runs gain15=1.5 after=2.0 gain30=3.0
    python3 sweep_table.py <out>/runs gain15=1.5 after=2.0 --scenarios=N1_reach_present,L1_shift

Each name=label pair is a campaign name and the label shown for it (e.g. the swept value).
"""
import glob
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import analyze  # noqa: E402
import motion_table  # noqa: E402

OFFSET = np.array([0.0, 0.0, 0.10])


def stop_metrics(path):
    d = np.load(path, allow_pickle=True)
    hand, tcp = d['hand'], d['tcp']
    evs = sorted((float(s), str(n)) for s, n, _ in d['events'])
    presents = [s for s, n in evs if n == 'present']
    out = {key: math.nan for key in ('lag', 'arr', 'over', 'settle', 'vmax', 'amax')}
    if not presents or len(tcp) < 20:
        return out
    t = tcp[:, 0]
    goal = np.stack([np.interp(t, hand[:, 0], hand[:, i]) for i in (1, 2, 3)], 1) + OFFSET
    dist = np.linalg.norm(tcp[:, 1:4] - goal, axis=1)
    p = presents[-1]
    nxt = [s for s, n in evs if s > p]
    end = min(nxt[0] if nxt else t[-1], p + 4.0)
    k0 = min(np.searchsorted(t, p), len(t) - 1)
    out['lag'] = float(dist[k0]) * 1000.0
    approach = goal[k0] - tcp[k0, 1:4]
    u = approach / max(np.linalg.norm(approach), 1e-9)
    near = np.nonzero((t >= p) & (t <= end) & (dist < 0.02))[0]
    if near.size:
        ta = t[near[0]]
        out['arr'] = ta - p
        w = (t >= ta) & (t <= min(ta + 1.5, end))
        past = (tcp[w, 1:4] - goal[w]) @ u
        out['over'] = max(float(past.max()), 0.0) * 1000.0
    # settle: first time after p from which the gripper stays within 10 mm for 0.3 s
    idx = np.nonzero((t >= p) & (t <= end))[0]
    for k in idx:
        w = (t >= t[k]) & (t <= t[k] + 0.3)
        if t[k] + 0.3 <= end and dist[w].max() < 0.010:
            out['settle'] = t[k] - p
            break
    # peak speed and acceleration over the whole run, on a 40 ms grid
    g = np.arange(t[0], t[-1], 0.04)
    pos = np.stack([np.interp(g, t, tcp[:, i]) for i in (1, 2, 3)], 1)
    v = np.diff(pos, axis=0) / 0.04
    a = np.diff(v, axis=0) / 0.04
    out['vmax'] = float(np.linalg.norm(v, axis=1).max())
    out['amax'] = float(np.linalg.norm(a, axis=1).max())
    return out


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--scenarios')]
    if len(args) < 2:
        raise SystemExit(__doc__)
    folder = args[0]
    campaigns = [tuple(a.split('=', 1)) if '=' in a else (a, a) for a in args[1:]]
    picked = [a.split('=', 1)[1] for a in sys.argv[1:] if a.startswith('--scenarios=')]
    found = sorted({re.match(r'.+?_([A-Z][0-9]_.+)_[0-9]+$', os.path.basename(p)[:-4]).group(1)
                    for p in glob.glob(os.path.join(folder, '*.npz'))
                    if re.match(r'.+?_([A-Z][0-9]_.+)_[0-9]+$', os.path.basename(p)[:-4])})
    scenarios = picked[0].split(',') if picked else found
    cols = [('lag', 'lag mm', 0), ('arr', 'arrival s', 2), ('over', 'overshoot mm', 0),
            ('settle', 'settle s', 2), ('t_release', 'release s', 2),
            ('false_stops', 'false stops', 0), ('vmax', 'peak speed m/s', 2),
            ('amax', 'peak acc m/s²', 1), ('cmd_jerk', 'cmd jerk RMS rad/s³', 1),
            ('trq_rate', 'torque rate p99 N·m/s', 0)]
    print('| Scenario | campaign | runs | ' + ' | '.join(c[1] for c in cols) + ' |')
    print('|' + '---|' * (len(cols) + 3))
    for scen in scenarios:
        for name, label in campaigns:
            runs = [r for r in sorted(glob.glob(os.path.join(folder, f'{name}_{scen}_*.npz')))
                    if re.fullmatch(rf'{re.escape(name)}_{scen}_\d+\.npz', os.path.basename(r))]
            if not runs:
                continue
            rows = []
            for r in runs:
                m = analyze.metrics(r)
                m.update(stop_metrics(r))
                m.update(motion_table.run_metrics(r, 0.10))
                rows.append(m)
            cells = []
            for key, _, dec in cols:
                vals = [x[key] for x in rows
                        if not (isinstance(x[key], float) and math.isnan(x[key]))]
                if not vals:
                    cells.append('–')
                elif key == 'false_stops':
                    cells.append(f'{sum(vals)}')
                else:
                    cells.append(f'{np.mean(vals):.{dec}f}')
            print(f'| {scen} | {label} | {len(runs)} | ' + ' | '.join(cells) + ' |')


if __name__ == '__main__':
    main()
