#!/usr/bin/env python3
"""Delay between the joint commands and the arm's motion, from recordings of campaign/probe.py.

python3 -s arm_delay.py N4_run1.npz [more.npz ...]
"""
import sys

import numpy as np

DT = 0.002  # s, common time grid


def smooth(v, seconds=0.05):
    n = max(3, int(seconds / DT) | 1)
    return np.convolve(v, np.ones(n) / n, mode='same')


def delay(path):
    d = np.load(path, allow_pickle=True)
    cmd, js = d['joint_cmd'], d['joints']
    if len(cmd) < 50 or len(js) < 50:
        return None, f'too little data: {len(cmd)} commands, {len(js)} joint states'
    tc, qc = cmd[:, 0], cmd[:, 4:11]
    tj, qj = js[:, 0], js[:, 1:8]
    ok = np.r_[True, np.diff(tc) > 0]
    tc, qc = tc[ok], qc[ok]
    ok = np.r_[True, np.diff(tj) > 0]
    tj, qj = tj[ok], qj[ok]
    t = np.arange(max(tc[0], tj[0]), min(tc[-1], tj[-1]), DT)
    if len(t) < 1000:
        return None, 'commands and joint states overlap for less than 2 s'
    vc = np.array([smooth(np.gradient(np.interp(t, tc, q), DT)) for q in qc.T])
    vj = np.array([smooth(np.gradient(np.interp(t, tj, q), DT)) for q in qj.T])
    lags = np.arange(0, int(0.6 / DT))
    score = []
    for k in lags:
        a, b = vc[:, :len(t) - k].ravel(), vj[:, k:].ravel()
        score.append(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b) + 1e-12))
    k = int(np.argmax(score))
    note = '' if score[k] > 0.9 else '  UNRELIABLE: the curves do not match well'
    if k in (0, len(lags) - 1):
        note += '  UNRELIABLE: at the edge of the search range'
    return k * DT, f'match {score[k]:.3f}, {len(cmd)} commands{note}'


if len(sys.argv) < 2:
    sys.exit(__doc__)
found = []
for p in sys.argv[1:]:
    s, info = delay(p)
    print(f'{p}: ' + (f'{s:.3f} s, ' if s is not None else '') + info)
    if s is not None and 'UNRELIABLE' not in info:
        found.append(s)
if found:
    print(f'typical {np.median(found):.3f} s, largest {max(found):.3f} s, from {len(found)} recording(s)')
