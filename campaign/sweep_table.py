"""Compare campaigns at the hand's last stop: arrival, overshoot, settling, release, smoothness.

For parameter sweeps (one campaign per value). Per run, at the hand's last stop (the handover
position): lag (gripper-goal distance when the hand stops), arrival (first time within 2 cm of
the goal after the stop), overshoot (furthest the gripper passes the goal along its approach
direction in the 1.5 s after arrival; lag behind the goal does not count),
settle (time after the stop until the gripper stays within 10 mm for 0.3 s); at the hand's last
turn, the orientation error when the turn ends, how far the gripper turns past the goal and the
time until it stays within 2° for 0.3 s (goal as Follow's FULL or HOLD mode, read from the run's
log; see turn_metrics); plus release time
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
TURN_SETTLED_DEG = 2.0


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


def quat_to_R(q):
    """Rotation matrices (N, 3, 3) of quaternions (N, 4) in x, y, z, w order."""
    q = q / np.linalg.norm(q, axis=1, keepdims=True)
    x, y, z, w = q.T
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)


def rot_angle(R):
    """Angle (rad) of rotation matrices (..., 3, 3)."""
    return np.arccos(np.clip((np.trace(R, axis1=-2, axis2=-1) - 1.0) / 2.0, -1.0, 1.0))


def rot_log(R):
    """Rotation vectors (..., 3) of rotation matrices (angles below pi)."""
    ang = rot_angle(R)
    v = np.stack([R[..., 2, 1] - R[..., 1, 2], R[..., 0, 2] - R[..., 2, 0],
                  R[..., 1, 0] - R[..., 0, 1]], -1)
    s = np.sin(ang)
    return v * np.where(s > 1e-9, ang / (2 * np.where(s > 1e-9, s, 1.0)), 0.5)[..., None]


def interp_R(tq, t, q):
    """Rotation matrices at times tq from quaternion samples q at t (normalised lerp)."""
    q = q.copy()
    for i in range(1, len(q)):
        if np.dot(q[i], q[i - 1]) < 0:
            q[i] = -q[i]
    return quat_to_R(np.column_stack([np.interp(tq, t, q[:, k]) for k in range(4)]))


def orientation_mode(path):
    """'FULL' or 'HOLD' from the motion server's goal line in the run's log, else None."""
    log = os.path.join(os.path.dirname(os.path.dirname(path)), 'logs',
                       os.path.basename(path)[:-4] + '.log')
    try:
        with open(log, errors='replace') as f:
            m = re.search(r'orientation (FULL|HOLD)', f.read())
    except OSError:
        return None
    return m.group(1) if m else None


def turn_metrics(path, settled_deg=TURN_SETTLED_DEG):
    """Orientation at the hand's last turn (a 'turn' or 'jump' event that turns the hand > 5°).

    Goal orientation as Follow defines it from the goal start (R0 hand, Q0 gripper, taken at the
    first Follow feedback): FULL R R0^T Q0 with R the hand orientation now, HOLD Q0.
    tlag: error (deg) when the hand's turn ends (its next 'present'); tover: furthest the gripper
    turns past the goal along the hand's turn axis (deg, lag does not count); tsettle: time after
    the turn's end until the error stays below settled_deg for 0.3 s.
    """
    out = {key: math.nan for key in ('tlag', 'tover', 'tsettle')}
    d = np.load(path, allow_pickle=True)
    if 'hand_pose' not in d.files or d['tcp'].shape[1] < 8 or not len(d['follow_fb']):
        return out
    mode = orientation_mode(path)
    if mode is None:
        return out
    hp, tcp = d['hand_pose'], d['tcp']
    th, qh = hp[:, 0], hp[:, 5:9]
    t, Rt = tcp[:, 0], quat_to_R(tcp[:, 4:8])
    evs = sorted((float(s), str(n)) for s, n, _ in d['events'])
    t0 = float(d['follow_fb'][0, 0])
    k0 = min(np.searchsorted(t, t0), len(t) - 1)
    R0 = interp_R(np.array([t[k0]]), th, qh)[0]
    Rh = interp_R(t, th, qh)
    goal = Rh @ R0.T @ Rt[k0] if mode == 'FULL' else np.broadcast_to(Rt[k0], Rt.shape)
    turns = []
    for i, (ts, name) in enumerate(evs):
        if name not in ('turn', 'jump'):
            continue
        ends = [s for s, n in evs[i + 1:] if n == 'present' and s >= ts]
        te = ends[0] if ends else ts
        Ra, Rb = interp_R(np.array([ts - 0.05, te + 0.2]), th, qh)
        rv = rot_log(Rb @ Ra.T)
        if np.degrees(np.linalg.norm(rv)) > 5.0:
            turns.append((ts, te, rv / np.linalg.norm(rv)))
    if not turns:
        return out
    ts, te, axis = turns[-1]
    nxt = [s for s, n in evs if s > te and n != 'present']
    end = min(nxt[0] if nxt else t[-1], te + 4.0)
    err = np.degrees(rot_angle(np.swapaxes(goal, -1, -2) @ Rt))
    along = np.degrees(rot_log(Rt @ np.swapaxes(goal, -1, -2)) @ axis)
    w = (t >= ts) & (t <= end)
    if not w.any():
        return out
    out['tlag'] = float(err[min(np.searchsorted(t, te), len(t) - 1)])
    out['tover'] = max(float(along[w].max()), 0.0)
    for k in np.nonzero((t >= te) & (t <= end))[0]:
        win = (t >= t[k]) & (t <= t[k] + 0.3)
        if t[k] + 0.3 <= end and err[win].max() < settled_deg:
            out['tsettle'] = t[k] - te
            break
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
            ('settle', 'settle s', 2), ('tlag', 'turn lag °', 1), ('tover', 'turn past °', 1),
            ('tsettle', 'turn settle s', 2), ('t_release', 'release s', 2),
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
                m.update(turn_metrics(r))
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
