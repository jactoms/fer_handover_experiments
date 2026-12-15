"""Smoothness of the arm's motion per run, from probe 2's joint records.

Judges what reaches the arm, e.g. velocity noise of an estimator fed forward by Follow. Per run,
from the scenario start to its end:

  cmd_jerk   rad/s^3, RMS of the joint-space jerk of the joint commands Follow streams (third
             difference of the commanded positions at their due times, norm over the 7 joints)
  cmd_p99    rad/s^3, 99th percentile of the same
  trq_rate   N·m/s, 99th percentile of the measured torque rate (largest joint at each sample)
  rest_mm_s  mm/s, RMS gripper speed while the true hand stands still (< 0.01 m/s, and turns
             < 0.05 rad/s where its twist is recorded) and the gripper is within 5 cm of its goal
             (hand + offset_z): the arm's jitter at rest
  joints_hz  rate of /joint_states received (a check that the probe kept up)

    python3 motion_table.py <out>/runs own rl [--offset-z 0.10]

Older recordings (without 'joints') give empty cells.
"""
import argparse
import glob
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from estimator_table import hand_at, hand_velocity  # noqa: E402


def third_difference(t, x):
    """Third derivative of x (rows = samples) by finite differences on non-uniform t."""
    v = np.diff(x, axis=0) / np.diff(t)[:, None]
    tv = 0.5 * (t[1:] + t[:-1])
    a = np.diff(v, axis=0) / np.diff(tv)[:, None]
    ta = 0.5 * (tv[1:] + tv[:-1])
    return np.diff(a, axis=0) / np.diff(ta)[:, None]


def run_metrics(path, offset_z):
    d = np.load(path, allow_pickle=True)
    out = {k: math.nan for k in ('cmd_jerk', 'cmd_p99', 'trq_rate', 'rest_mm_s', 'joints_hz')}
    evs = sorted((float(s), str(n)) for s, n, _ in d['events'])
    starts = [s for s, n in evs if 'start' in n]
    ends = [s for s, n in evs if n == 'end' or n.endswith('end')]
    if not starts or 'joints' not in d.files or d['joints'].ndim != 2 or len(d['joints']) < 50:
        return out
    t0 = starts[0]
    t1 = ends[-1] if ends and ends[-1] > t0 else np.inf

    cmd = d['joint_cmd'] if 'joint_cmd' in d.files else np.zeros((0, 0))
    if cmd.ndim == 2 and len(cmd) > 50:
        # each command's last point is due at its stamp + time_from_start: use that time, not
        # the probe's receive time (which jitters with the probe's own scheduling)
        tc = cmd[:, 1] + cmd[:, 3]
        sel = (tc >= t0) & (tc <= t1)
        tc, c = tc[sel], cmd[sel]
        tc, keep = np.unique(tc, return_index=True)
        c = c[keep]
        if len(c) > 10:
            j = np.linalg.norm(third_difference(tc, c[:, 4:11]), axis=1)
            out['cmd_jerk'] = float(np.sqrt(np.mean(j ** 2)))
            out['cmd_p99'] = float(np.percentile(j, 99))

    js = d['joints']
    js = js[(js[:, 0] >= t0) & (js[:, 0] <= t1)]
    _, keep = np.unique(js[:, 0], return_index=True)
    js = js[np.sort(keep)]
    if len(js) > 10:
        out['joints_hz'] = float((len(js) - 1) / (js[-1, 0] - js[0, 0]))
        eff = js[:, 15:22]
        if np.all(np.isfinite(eff)):
            rate = np.abs(np.diff(eff, axis=0)) / np.diff(js[:, 0])[:, None]
            out['trq_rate'] = float(np.percentile(rate.max(axis=1), 99))

    tcp, hand = d['tcp'], d['hand']
    if 'tcp_stamp' in d.files and len(d['tcp_stamp']) == len(tcp) and len(tcp) > 20:
        # the transform's own stamp, one sample per stamp (the probe samples faster than TF moves)
        stamps, keep = np.unique(d['tcp_stamp'][:, 1], return_index=True)
        tcp = np.column_stack([stamps, tcp[keep, 1:]])
    if len(tcp) > 20 and len(hand) > 20:
        tt = tcp[:, 0]
        sel = (tt >= max(t0, hand[0, 0])) & (tt <= min(t1, hand[-1, 0]))
        tt, pp = tt[sel], tcp[sel, 1:4]
        if len(tt) > 10:
            goal = hand_at(hand, tt) + np.array([0.0, 0.0, offset_z])
            near = np.linalg.norm(pp - goal, axis=1) < 0.05
            still = np.linalg.norm(hand_velocity(hand, tt), axis=1) < 0.01
            tw = d['hand_twist'] if 'hand_twist' in d.files else np.zeros((0, 0))
            if tw.ndim == 2 and len(tw) > 20:
                # nor turning: with orientation FULL the gripper rightly moves round a turning hand
                w = np.linalg.norm(tw[:, 4:7], axis=1)
                still &= np.interp(tt, tw[:, 0], w) < 0.05
            speed = np.linalg.norm(np.gradient(pp, tt, axis=0), axis=1)
            mask = near & still
            if mask.sum() > 10:
                out['rest_mm_s'] = float(np.sqrt(np.mean(speed[mask] ** 2))) * 1000.0
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('folder')
    ap.add_argument('names', nargs='+')
    ap.add_argument('--offset-z', type=float, default=0.10)
    args = ap.parse_args()
    pattern = re.compile(r'(.+?)_([A-Z][0-9]_.+)_([0-9]+)$')
    runs = {}
    for path in sorted(glob.glob(os.path.join(args.folder, '*.npz'))):
        m = pattern.match(os.path.basename(path)[:-4])
        if m and m.group(1) in args.names:
            runs.setdefault((m.group(2), m.group(1)), []).append(run_metrics(path, args.offset_z))
    cols = [('cmd_jerk', 'cmd jerk RMS rad/s³', 1), ('cmd_p99', 'cmd jerk p99 rad/s³', 1),
            ('trq_rate', 'torque rate p99 N·m/s', 0), ('rest_mm_s', 'gripper at rest mm/s', 1),
            ('joints_hz', 'joint_states Hz', 0)]
    print('| Scenario | campaign | runs | ' + ' | '.join(c[1] for c in cols) + ' |')
    print('|' + '---|' * (len(cols) + 3))
    for scen in sorted({s for s, _ in runs}):
        for name in args.names:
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
