"""Export recorded campaigns as tables: one row per run, and each run's time series.

    python3 export.py <out>/runs <dest folder> [name1,name2,...]

Writes into <dest folder>:
  runs.csv    one row per run: campaign, scenario, seed, the handover metrics (analyze.py), the
              metrics at the hand's last stop (sweep_table.py), the estimator metrics
              (estimator_table.py), the gripper's largest turn and joint 7's range; for lost-hand
              runs (scenario "<name>@<t>s") the last measurement's time, how far the gripper
              still moved after it (m) and when it stopped (s after the last measurement)
  series.csv  every run resampled at 20 Hz from the scenario start to its end + 2 s: true hand,
              gripper (minus Follow's 0.10 m offset in z, so it lies on the hand when it holds
              the goal), estimate and target (position, m), the gripper-goal distance, the true
              and the estimated hand speed, the target's mode, and the events (one per row where
              they fall)

Times are seconds after the scenario start. Values are rounded to 0.1 mm, 1 ms, 0.001 m/s.
"""
import csv
import glob
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import analyze  # noqa: E402
import estimator_table  # noqa: E402
import sweep_table  # noqa: E402

RATE = 20.0
OFFSET = np.array([0.0, 0.0, 0.10])
NAME = re.compile(r'(.+?)_([A-Z][0-9]_[A-Za-z0-9_]+?)(?:_at([0-9p]+))?_([0-9]+)$')


def quat_angle(a, b):
    d = abs(float(np.dot(a, b)) / (np.linalg.norm(a) * np.linalg.norm(b)))
    return math.degrees(2.0 * math.acos(min(1.0, d)))


def interp(t, data, cols):
    return np.stack([np.interp(t, data[:, 0], data[:, c]) for c in cols], 1)


def clean(v, digits):
    if v is None or (isinstance(v, float) and (math.isnan(v) or math.isinf(v))):
        return ''
    if isinstance(v, (bool, np.bool_)) or digits == 0:
        return int(round(float(v)))
    return round(float(v), digits)


def main():
    if len(sys.argv) < 3:
        raise SystemExit(__doc__)
    folder, dest = sys.argv[1], sys.argv[2]
    only = set(sys.argv[3].split(',')) if len(sys.argv) > 3 else set()
    os.makedirs(dest, exist_ok=True)
    run_rows, series_rows = [], []
    for path in sorted(glob.glob(os.path.join(folder, '*.npz'))):
        m = NAME.match(os.path.basename(path)[:-4])
        if not m or (only and m.group(1) not in only):
            continue
        campaign, scenario, lost_at, seed = m.group(1), m.group(2), m.group(3), int(m.group(4))
        if lost_at:  # lost-hand runs: the time of the loss is part of the case
            scenario = f"{scenario}@{lost_at.replace('p', '.')}s"
        d = np.load(path, allow_pickle=True)
        evs = sorted((float(s), str(n), float(t)) for s, n, t in d['events'])
        if not evs or len(d['tcp']) < 10 or len(d['hand']) < 10:
            continue
        t0 = float(np.median([s - t for s, _, t in evs]))
        row = {'campaign': campaign, 'scenario': scenario, 'seed': seed,
               'lost_at': lost_at.replace('p', '.') if lost_at else ''}
        row.update(analyze.metrics(path))
        row.update(sweep_table.stop_metrics(path))
        row.update(estimator_table.run_metrics(path))
        tcp = d['tcp']
        k = np.nonzero(tcp[:, 0] >= t0)[0]
        row['turn'] = (max(quat_angle(tcp[k[0], 4:8], q) for q in tcp[k[0]:, 4:8])
                       if k.size and tcp.shape[1] >= 8 else math.nan)
        j7 = d['joint7'] if 'joint7' in d.files else np.zeros((0, 2))
        row['joint7_range'] = math.degrees(np.ptp(j7[:, 1])) if len(j7) else math.nan
        meas = d['meas'] if 'meas' in d.files else np.zeros((0, 4))
        row['last_meas'] = meas[-1, 0] - t0 if lost_at and len(meas) else math.nan
        row['moved_after_loss'] = row['stop_after_loss'] = math.nan
        if lost_at and len(meas):
            # how far the gripper still moved after the last measurement, and when it stopped
            # (speed below 0.01 m/s from then on, over 0.1 s windows)
            after = tcp[tcp[:, 0] >= meas[-1, 0]]
            if len(after) > 5:
                row['moved_after_loss'] = float(
                    np.linalg.norm(after[:, 1:4] - after[0, 1:4], axis=1).max())
                g = np.arange(after[0, 0], after[-1, 0], 0.1)
                p = np.stack([np.interp(g, after[:, 0], after[:, i]) for i in (1, 2, 3)], 1)
                v = np.linalg.norm(np.diff(p, axis=0), axis=1) / 0.1
                moving = np.nonzero(v >= 0.01)[0]
                row['stop_after_loss'] = float(g[moving[-1] + 1] - g[0]) if moving.size else 0.0
        row.pop('error', None)
        run_rows.append(row)

        # time series
        end = max(s for s, _, _ in evs) + 2.0
        t = np.arange(t0, min(end, tcp[-1, 0], d['hand'][-1, 0]), 1.0 / RATE)
        hand = interp(t, d['hand'], (1, 2, 3))
        grip = interp(t, tcp, (1, 2, 3))
        dist = np.linalg.norm(grip - (hand + OFFSET), axis=1)
        vtrue = np.linalg.norm(estimator_table.hand_velocity(d['hand'], t), axis=1)
        est = d['est'] if 'est' in d.files and len(d['est']) > 5 else None
        tgt = d['target'] if 'target' in d.files and len(d['target']) > 5 else None
        state = d['state'] if len(d['state']) > 5 else None

        # where a stream stopped (a lost hand), do not draw its last value on
        def upto(data):
            return t <= data[-1, 0] + 0.1
        if est is not None:
            e = interp(t, est, (1, 2, 3))
            ev = np.linalg.norm(interp(t, est, (4, 5, 6)), axis=1)
            ok_e = upto(est) & (t >= est[0, 0])
        if tgt is not None:
            g = interp(t, tgt, (1, 2, 3))
            ok_g = upto(tgt) & (t >= tgt[0, 0])
        if state is not None:
            idx = np.clip(np.searchsorted(state[:, 0], t) - 1, 0, len(state) - 1)
            mode = state[idx, 1]
        marks = {}
        for s, name, _ in evs:
            i = int(round((s - t0) * RATE))
            marks.setdefault(i, []).append(name)
        for rel in (d['release'] if len(d['release']) else []):
            marks.setdefault(int(round((float(rel) - t0) * RATE)), []).append('release')
        if lost_at:
            marks.setdefault(int(round(row['last_meas'] * RATE)), []).append('lost')
        for i, ti in enumerate(t):
            r = {'campaign': campaign, 'scenario': scenario, 'seed': seed,
                 't': round(ti - t0, 3),
                 'hand_x': clean(hand[i, 0], 4), 'hand_y': clean(hand[i, 1], 4),
                 'hand_z': clean(hand[i, 2], 4),
                 'grip_x': clean(grip[i, 0], 4), 'grip_y': clean(grip[i, 1], 4),
                 'grip_z': clean(grip[i, 2] - OFFSET[2], 4),
                 'dist': clean(dist[i], 4), 'v_true': clean(vtrue[i], 3),
                 'est_x': '', 'est_y': '', 'est_z': '', 'v_est': '',
                 'tgt_x': '', 'tgt_y': '', 'tgt_z': '', 'mode': '',
                 'event': ' '.join(marks.get(i, []))}
            if est is not None and ok_e[i]:
                r.update(est_x=clean(e[i, 0], 4), est_y=clean(e[i, 1], 4),
                         est_z=clean(e[i, 2], 4), v_est=clean(ev[i], 3))
            if tgt is not None and ok_g[i]:
                r.update(tgt_x=clean(g[i, 0], 4), tgt_y=clean(g[i, 1], 4),
                         tgt_z=clean(g[i, 2], 4))
            if state is not None:
                r['mode'] = int(mode[i])
            series_rows.append(r)

    digits = {'seed': 0, 'false_stops': 0, 'released': 0, 'early': 0, 'early_short': 0}
    with open(os.path.join(dest, 'runs.csv'), 'w', newline='') as f:
        keys = ['campaign', 'scenario', 'seed', 'lost_at'] + sorted(
            {k for r in run_rows for k in r} - {'campaign', 'scenario', 'seed', 'lost_at'})
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in run_rows:
            w.writerow({k: (r[k] if k in ('campaign', 'scenario', 'lost_at')
                            else clean(r.get(k), digits.get(k, 4))) for k in keys})
    with open(os.path.join(dest, 'series.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(series_rows[0]) if series_rows else ['campaign'])
        w.writeheader()
        w.writerows(series_rows)
    print(f'{dest}: {len(run_rows)} runs, {len(series_rows)} samples')


if __name__ == '__main__':
    main()
