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
  gap_max   ms, the longest time without a new estimate after the scenario start (dropouts the
            estimator does not bridge; start-up is left out)
  From the full records of probe 2 (empty for older recordings):
  rot_rms   deg, RMS orientation error of the estimate to the true hand
  w_rest    rad/s, RMS of the estimated angular speed while the true hand is still
  nees      mean normalised estimation error squared of the position (3 = consistent; much more:
            the covariance is too small, overconfident; much less: too cautious)
  pred_pub  estimates published without a new measurement after the scenario start (a filter that
            keeps predicting on its own, e.g. robot_localization after sensor_timeout)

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
                                 'gap_max', 'rot_rms', 'w_rest', 'nees', 'pred_pub')}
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
    starts = [float(s) for s, n, _ in d['events'] if 'start' in str(n)]
    t_start = starts[0] if starts else t[0]
    after = t[t >= t_start]
    if len(after) > 1:
        out['gap_max'] = float(np.max(np.diff(after))) * 1000.0
    if 'est_full' in d.files and d['est_full'].ndim == 2 and len(d['est_full']) > 20:
        full_metrics(d, out, hand, t_start, rest_threshold=0.01)
    return out


def quat_angle(qa, qb):
    """Angle (rad) between unit quaternions given as rows qx, qy, qz, qw."""
    dot = np.abs(np.sum(qa * qb, axis=1)) / (np.linalg.norm(qa, axis=1) * np.linalg.norm(qb, axis=1))
    return 2.0 * np.arccos(np.clip(dot, 0.0, 1.0))


def full_metrics(d, out, hand, t_start, rest_threshold):
    """Orientation, angular velocity, consistency and own predictions from probe 2's records."""
    ef = d['est_full']
    ef = ef[(ef[:, 0] >= hand[0, 0]) & (ef[:, 0] <= hand[-1, 0])]
    if len(ef) < 20:
        return
    t = ef[:, 0]
    hp = d['hand_pose'] if 'hand_pose' in d.files else np.zeros((0, 9))
    if hp.ndim == 2 and len(hp) > 20:
        idx = np.clip(np.searchsorted(hp[:, 0], t), 0, len(hp) - 1)
        out['rot_rms'] = float(np.degrees(np.sqrt(np.mean(quat_angle(ef[:, 6:10],
                                                                       hp[idx, 5:9]) ** 2))))
    speed = np.linalg.norm(hand_velocity(hand, t), axis=1)
    rest = speed < rest_threshold
    if rest.sum() > 10:
        out['w_rest'] = float(np.sqrt(np.mean(np.sum(ef[rest, 13:16] ** 2, axis=1))))
    if ef.shape[1] >= 16 + 72:
        err = ef[:, 3:6] - hand_at(hand, t)
        cov = ef[:, 16:52].reshape(-1, 6, 6)[:, :3, :3]
        ok = np.all(np.isfinite(cov), axis=(1, 2)) & (np.abs(np.linalg.det(cov)) > 0)
        if ok.sum() > 10:
            sol = np.linalg.solve(cov[ok], err[ok][:, :, None])[:, :, 0]
            out['nees'] = float(np.mean(np.sum(err[ok] * sol, axis=1)))
    meas = d['meas']
    if len(meas):
        mstamps = set(np.round(meas[:, 0], 6))
        out['pred_pub'] = float(sum(1 for x in t[t >= t_start] if round(x, 6) not in mstamps))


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
            ('v_err', 'v error m/s', 3), ('lag', 'lag ms', 0), ('gap_max', 'gap max ms', 0),
            ('rot_rms', 'rot RMS deg', 2), ('w_rest', 'w at rest rad/s', 3),
            ('nees', 'NEES pos', 1), ('pred_pub', 'own predictions', 0)]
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
