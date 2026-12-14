"""Judge the hand estimate on its own: error to the true hand, noise at rest, lag, robustness.

Uses the runs recorded by probe.py (true hand, the measurement after the fault injector, the
estimate /hand_estimator/odometry), so it compares any two estimators that publish the same
Odometry, e.g. the own filter against robot_localization. Per run:

  pos_rms   mm, RMS position error of the estimate to the true hand (at the estimate's stamps)
  pos_p99   mm, 99th percentile of that error (outliers and dropouts show here)
  meas_rms  mm, the same for the raw measurement (how much the estimator removes)
  v_rest    m/s, RMS of the estimated speed while the true hand is still (< 0.01 m/s): velocity
            noise at rest, which the target feeds to Follow
  v_err     m/s, RMS velocity error while the hand moves faster than 0.05 m/s
  lag       ms, the delay of the estimate: the shift of the true hand (0-300 ms) that fits the
            estimate best while the hand moves
  gap_max   ms, the longest time without a new estimate (dropouts the estimator does not bridge)

    python3 estimator_table.py <out>/runs own rl            # campaigns "own" and "rl"

Prints a markdown table per scenario, mean of the seeds.
"""
import glob
import math
import os
import re
import sys

import numpy as np


def hand_at(hand, t, shift=0.0):
    return np.stack([np.interp(t - shift, hand[:, 0], hand[:, i]) for i in (1, 2, 3)], 1)


def hand_velocity(hand, t):
    """True hand velocity from central differences over 40 ms."""
    a, b = hand_at(hand, t, 0.02), hand_at(hand, t, -0.02)
    return (b - a) / 0.04


def run_metrics(path):
    d = np.load(path, allow_pickle=True)
    out = {k: math.nan for k in ('pos_rms', 'pos_p99', 'meas_rms', 'v_rest', 'v_err', 'lag',
                                 'gap_max')}
    if 'est' not in d.files or len(d['est']) < 20 or len(d['hand']) < 20:
        return out
    hand, est = d['hand'], d['est']
    # only while the true hand is recorded
    est = est[(est[:, 0] >= hand[0, 0]) & (est[:, 0] <= hand[-1, 0])]
    if len(est) < 20:
        return out
    t = est[:, 0]
    err = np.linalg.norm(est[:, 1:4] - hand_at(hand, t), axis=1)
    out['pos_rms'] = float(np.sqrt(np.mean(err ** 2))) * 1000.0
    out['pos_p99'] = float(np.percentile(err, 99)) * 1000.0
    meas = d['meas'] if 'meas' in d.files else np.zeros((0, 4))
    if len(meas) > 20:
        m = meas[(meas[:, 0] >= hand[0, 0]) & (meas[:, 0] <= hand[-1, 0])]
        merr = np.linalg.norm(m[:, 1:4] - hand_at(hand, m[:, 0]), axis=1)
        out['meas_rms'] = float(np.sqrt(np.mean(merr ** 2))) * 1000.0
    vtrue = hand_velocity(hand, t)
    speed = np.linalg.norm(vtrue, axis=1)
    rest, moving = speed < 0.01, speed > 0.05
    if rest.sum() > 10:
        out['v_rest'] = float(np.sqrt(np.mean(np.sum(est[rest, 4:7] ** 2, axis=1))))
    if moving.sum() > 10:
        out['v_err'] = float(np.sqrt(np.mean(np.sum((est[moving, 4:7] - vtrue[moving]) ** 2,
                                                    axis=1))))
        shifts = np.arange(0.0, 0.301, 0.005)
        cost = [np.mean(np.sum((est[moving, 1:4] - hand_at(hand, t[moving], s)) ** 2, axis=1))
                for s in shifts]
        out['lag'] = float(shifts[int(np.argmin(cost))]) * 1000.0
    out['gap_max'] = float(np.max(np.diff(t))) * 1000.0
    return out


def main():
    if len(sys.argv) < 3:
        raise SystemExit(__doc__)
    folder, names = sys.argv[1], sys.argv[2:]
    pattern = re.compile(r'(.+?)_([A-Z][0-9]_.+)_([0-9]+)$')
    runs = {}
    for path in sorted(glob.glob(os.path.join(folder, '*.npz'))):
        m = pattern.match(os.path.basename(path)[:-4])
        if m and m.group(1) in names:
            runs.setdefault((m.group(2), m.group(1)), []).append(run_metrics(path))
    cols = [('pos_rms', 'pos RMS mm', 1), ('pos_p99', 'pos p99 mm', 1),
            ('meas_rms', 'meas RMS mm', 1), ('v_rest', 'v at rest m/s', 3),
            ('v_err', 'v error m/s', 3), ('lag', 'lag ms', 0), ('gap_max', 'gap max ms', 0)]
    print('| Scenario | campaign | runs | ' + ' | '.join(c[1] for c in cols) + ' |')
    print('|' + '---|' * (len(cols) + 3))
    for scen in sorted({s for s, _ in runs}):
        for name in names:
            rows = runs.get((scen, name))
            if not rows:
                continue
            cells = []
            for key, _, dec in cols:
                vals = [r[key] for r in rows if not math.isnan(r[key])]
                cells.append(f'{np.mean(vals):.{dec}f}' if vals else '–')
            print(f'| {scen} | {name} | {len(rows)} | ' + ' | '.join(cells) + ' |')


if __name__ == '__main__':
    main()
