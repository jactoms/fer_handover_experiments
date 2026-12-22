#!/usr/bin/env python3
"""
Drift after the stop, from the arm's true pose: robot recordings of probe.py (--joints-topic).

The TCP comes from the 1 kHz joint states (/fer/joint_states) by the FER's forward kinematics
(Craig DH, flange 0.107 m, TCP 0.1034 m along the flange z axis; matches TF base -> fer_hand_tcp
within 0.02 mm median). So runs with --tcp-source tf and joints are measured the same way, unlike
handover_real.py's "at most ... mm", which uses each mode's own arm pose (TF up to 70 ms old, or
Follow's /motion/tcp_pose).

Per run, at the last change of handover_target's mode to STOPPED (the withdrawal):
  speed      the arm's speed at the stop, mm/s
  drift      the largest distance from the arm's position at the stop within 3 s, mm, and when
  cmd        the largest distance of the commanded TCP (the joint commands' last points), mm
  goal       where the frozen goal lies from the arm at the stop: along the motion and in all, mm
  end        the arm's distance from the frozen goal 3 s after the stop, mm

    python3 -s campaign/real_drift.py results/real/A3_N4_hold_0?.npz results/real/A3_N4_tf_0?.npz
"""
import argparse
import os

import numpy as np

# FER (Panda) DH parameters, Craig convention: (a, d, alpha) per joint
DH = [(0, 0.333, 0), (0, 0, -np.pi / 2), (0, 0.316, np.pi / 2), (0.0825, 0, np.pi / 2),
      (-0.0825, 0.384, -np.pi / 2), (0, 0, np.pi / 2), (0.088, 0, np.pi / 2)]
FLANGE = 0.107
TCP = 0.1034
OFFSET = np.array([0.0, 0.0, 0.10])  # the goal above the target (offset 0.1, hold)


def link(a, d, alpha, theta):
    ca, sa, ct, st = np.cos(alpha), np.sin(alpha), np.cos(theta), np.sin(theta)
    return np.array([[ct, -st, 0, a], [st * ca, ct * ca, -sa, -d * sa],
                     [st * sa, ct * sa, ca, d * ca], [0, 0, 0, 1]])


def tcp(q):
    """Return the TCP position in base for the 7 joint angles q."""
    m = np.eye(4)
    for (a, d, alpha), theta in zip(DH, q):
        m = m @ link(a, d, alpha, theta)
    m = m @ link(0, FLANGE, 0, 0)
    return m[:3, 3] + m[:3, 2] * TCP


def analyse(path, step=2):
    """Return the measures of one recording, or None without a stop."""
    d = np.load(path, allow_pickle=True)
    js = d['joints'][::step]
    t = js[:, 0]
    p = np.array([tcp(r[1:8]) for r in js])
    state = d['state_full']
    mode, ts = state[:, 1], state[:, 0]
    changes = np.where((mode[1:] == 1) & (mode[:-1] != 1))[0] + 1
    if len(changes) == 0:
        return None
    t0 = ts[changes[-1]]
    i0 = min(np.searchsorted(t, t0), len(t) - 1)
    p0 = p[i0]
    k = max(1, int(round(0.02 / np.median(np.diff(t)))))
    a, b = max(i0 - k, 0), min(i0 + k, len(t) - 1)
    v0 = (p[b] - p[a]) / (t[b] - t[a])
    after = (t >= t0) & (t <= t0 + 3.0)
    dist = np.linalg.norm(p[after] - p0, axis=1)
    imax = int(np.argmax(dist))
    target = d['target_full']
    j = min(np.searchsorted(target[:, 0], t0 + 0.005), len(target) - 1)
    goal = target[j, 2:5] + OFFSET
    cmd = d['joint_cmd']
    due = cmd[:, 1] + cmd[:, 3]
    window = (due >= t0 - 0.3) & (due <= t0 + 3.0)
    q = np.array([tcp(r[4:11]) for r in cmd[window]]) if window.any() else np.zeros((0, 3))
    speed = np.linalg.norm(v0)
    ahead = np.dot(goal - p0, v0 / speed) if speed > 1e-4 else float('nan')
    return {'speed': speed * 1000, 'drift': dist[imax] * 1000,
            'drift_at': t[after][imax] - t0,
            'cmd': np.linalg.norm(q - p0, axis=1).max() * 1000 if len(q) else float('nan'),
            'goal_ahead': ahead * 1000, 'goal': np.linalg.norm(goal - p0) * 1000,
            'end': np.linalg.norm(p[after][-1] - goal) * 1000}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('recordings', nargs='+')
    args = ap.parse_args()
    print(f'{"recording":24s} {"speed":>7s} {"drift":>7s} {"at":>6s} {"cmd":>7s} '
          f'{"goal ahead":>10s} {"goal":>6s} {"end":>5s}')
    for path in args.recordings:
        r = analyse(path)
        name = os.path.basename(path)[:-4]
        if r is None:
            print(f'{name:24s} no stop')
            continue
        print(f'{name:24s} {r["speed"]:5.0f}/s {r["drift"]:5.1f}mm {r["drift_at"]:+5.2f}s '
              f'{r["cmd"]:5.1f}mm {r["goal_ahead"]:8.1f}mm {r["goal"]:4.1f}mm {r["end"]:3.1f}mm')


if __name__ == '__main__':
    main()
