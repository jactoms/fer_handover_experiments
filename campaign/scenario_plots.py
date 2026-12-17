#!/usr/bin/env python3
"""
Path plots and key numbers of every hand scenario (fer_hand_sim), for the scenario catalogue.

  python3 campaign/scenario_plots.py [--out DIR] [--seeds 1 2] [--stat-seeds 20] [scenario ...]

Per scenario one PNG (<name>.png): top view and side view of the hand's path for the plotted
seeds, with the robot base, the Follow box at hand level (gripper box minus the 10 cm offset,
taken straight up as HOLD does for a hand that starts at the rest orientation) and, for a
region with one, its reach limit; the transfer region filled where the scenario draws its reach
targets from it, else only outlined, with the fixed targets of the scenario file marked; the
rest region, labelled with what the scenario uses it for. Below: the hand speed over time with
the phases; the hand's turn from its rest orientation over time when the scenario turns the
hand. Also facts.json: the phase times of the plotted seeds, which regions the scenario uses
and, over --stat-seeds seeds (0 … N-1), duration, path length, peak speed before the withdraw
and during it, peak turn and peak turning speed.

Needs numpy, scipy, PyYAML and matplotlib (the dev container has them) and reads the scenario
files from the source tree (no ROS, no build): run it from the repository root with
PYTHONPATH=ros2_ws/src/fer_hand_sim.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / 'ros2_ws' / 'src' / 'fer_hand_sim'
sys.path.insert(0, str(SIM))

from fer_hand_sim.scenario.loader import load, load_regions, resolve  # noqa: E402
from fer_hand_sim.scenario.rotation import rotvec_from_quat  # noqa: E402

SCENARIOS = SIM / 'scenarios'
SEED_COLORS = ['#257de0', '#f47230']      # categorical slots 1 and 2
SEED_STYLES = ['-', (0, (5, 2))]
INK, INK2, GRID = '#191919', '#666666', '#e6e6e6'
DT = 0.004


def sample(resolved):
    source = resolved.source()
    ts = np.arange(0.0, source.end_time + 0.3, DT)
    states = [source.sample(t) for t in ts]
    p = np.array([s.position for s in states])
    v = np.array([np.linalg.norm(s.velocity) for s in states])
    turn = np.array([np.linalg.norm(rotvec_from_quat(s.orientation)) for s in states])
    w = np.array([np.linalg.norm(s.angular_velocity) for s in states])
    return ts, p, v, turn, w, source.end_time


def label_of(event):
    d = event['data']
    return str(d.get('name', d.get('type', event['kind'])))


def region_use(spec):
    """
    What the scenario takes from its region, read from the file as written.

    Returns (transfer, start_in_rest, withdraw_to_rest, targets): whether a reach target is drawn
    from the transfer box, whether the start is drawn from the rest box, whether a withdraw ends
    in the rest box, and the reach targets given as fixed points (where a fixed `change` follows a
    reach, its offset is added: the hand ends there).
    """
    def from_region(value, name):
        return isinstance(value, dict) and value.get('region') == name

    transfer, withdraw_to_rest, targets, last_fixed = False, False, [], False
    for item in spec.get('phases') or []:
        kind, params = next(iter(item.items()))
        params = params or {}
        if kind == 'reach':
            to = params.get('to', {'region': 'transfer'})
            if from_region(to, 'transfer'):
                transfer = True
            elif isinstance(to, (list, tuple)):
                targets.append([float(v) for v in to])
            last_fixed = isinstance(to, (list, tuple))
        elif kind == 'change' and last_fixed and isinstance(params.get('offset'), (list, tuple)):
            targets[-1] = [t + float(o) for t, o in zip(targets[-1], params['offset'])]
        elif kind == 'withdraw':
            withdraw_to_rest |= from_region(params.get('to', {'region': 'rest'}), 'rest')
    start_in_rest = from_region(spec.get('rest', {'region': 'rest'}), 'rest')
    return transfer, start_in_rest, withdraw_to_rest, targets


def rest_label(start_in_rest, withdraw_to_rest):
    if start_in_rest and withdraw_to_rest:
        return 'rest region (start and end of the path)'
    if start_in_rest:
        return 'rest region (start of the path)'
    if withdraw_to_rest:
        return 'rest region (end of the withdraw)'
    return 'rest region (not used here)'


def box_xy(ax, box, a, b, **kw):
    import matplotlib.patches as mp
    lo, hi = np.asarray(box.lo), np.asarray(box.hi)
    ax.add_patch(mp.Rectangle((lo[a], lo[b]), hi[a] - lo[a], hi[b] - lo[b], **kw))


def plot(name, regions, seeds, out):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import matplotlib.patches as mp

    spec = load(SCENARIOS / f'{name}.yaml')
    region = regions[spec.get('region', 'default')]
    runs = [(seed, resolve(spec, seed, regions)) for seed in seeds]
    data = [(seed, r, *sample(r)) for seed, r in runs]
    turns = max(d[5].max() for d in data) > np.radians(1.0)
    transfer_used, start_in_rest, withdraw_to_rest, targets = region_use(spec)

    plt.rcParams.update({'font.size': 8, 'axes.edgecolor': INK2, 'axes.labelcolor': INK,
                         'xtick.color': INK2, 'ytick.color': INK2, 'axes.titlesize': 8.5,
                         'axes.titleweight': 'bold', 'axes.titlelocation': 'left'})
    rows = 3 if turns else 2
    fig = plt.figure(figsize=(9.0, 3.0 + 1.6 * (rows - 1)))
    gs = fig.add_gridspec(rows, 2, height_ratios=[2.2] + [1.0] * (rows - 1), hspace=0.55,
                          wspace=0.22, top=0.80 if rows == 2 else 0.84)
    ax_top, ax_side = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[0, 1])
    ax_v = fig.add_subplot(gs[1, :])
    ax_t = fig.add_subplot(gs[2, :], sharex=ax_v) if turns else None

    off = np.asarray(region.gripper_offset)
    boxes = [(region, 'Follow box' if spec.get('region', 'default') == 'default'
              else 'wide Follow box')]
    if spec.get('region', 'default') != 'default':
        boxes.insert(0, (regions['default'], 'default Follow box'))
    for ax, (a, b) in ((ax_top, (0, 1)), (ax_side, (0, 2))):
        for i, (reg, lab) in enumerate(boxes):
            fb = reg.follow_box
            lo, hi = np.asarray(fb.lo) - off, np.asarray(fb.hi) - off
            ax.add_patch(mp.Rectangle((lo[a], lo[b]), hi[a] - lo[a], hi[b] - lo[b], fill=False,
                                      ec=INK2, lw=1.0, ls='-' if i == len(boxes) - 1 else ':',
                                      label=f'{lab} (hand level)'))
        if transfer_used:
            box_xy(ax, region.transfer, a, b, fc='#cce3fd', ec='none', alpha=0.6,
                   label='transfer region (reach targets drawn here)')
        else:
            box_xy(ax, region.transfer, a, b, fill=False, ec='#8fbcef', lw=0.8, ls='--',
                   label='transfer region (not used here)')
        box_xy(ax, region.rest, a, b, fc='#eeeeee', ec='#9c9c9c', lw=0.6,
               label=rest_label(start_in_rest, withdraw_to_rest))
        for t in targets:
            ax.plot(t[a], t[b], 'x', ms=6, mew=1.5, color=INK, zorder=5,
                    label='reach target (fixed in the scenario)')
        for seed, r, ts, p, v, turn, w, end in data:
            k = seeds.index(seed)
            ax.plot(p[:, a], p[:, b], color=SEED_COLORS[k], ls=SEED_STYLES[k], lw=1.6,
                    label=f'seed {seed}')
            ax.plot(p[0, a], p[0, b], 'o', ms=5, mfc='white', mec=SEED_COLORS[k], mew=1.4)
            idx = np.searchsorted(ts, [e['t'] for e in r.events if 0 <= e['t'] <= end])
            ax.plot(p[idx, a], p[idx, b], '|', ms=7, color=SEED_COLORS[k], mew=1.2)
        ax.grid(color=GRID, lw=0.6)
        ax.set_aspect('equal')
    if region.follow_reach is not None:
        # The gripper goal must also stay within radius of center: at hand level the centre
        # drops by the offset. Side view: the limit at y = 0. Top view: at the height where the
        # hand presents (first seed), where the limit is a circle of smaller radius.
        center, radius = region.follow_reach
        c = np.asarray(center) - off
        ax_side.add_patch(mp.Circle((c[0], c[2]), radius, fill=False, ec=INK2, lw=0.9,
                                    ls='-.'))
        seed0, r0, ts0, p0 = data[0][:4]
        t_pres = [e['t'] for e in r0.events if label_of(e) == 'present']
        z = p0[np.searchsorted(ts0, t_pres[0]), 2] if t_pres else p0[:, 2].max()
        dz = z - c[2]
        if abs(dz) < radius:
            ax_top.add_patch(mp.Circle((c[0], c[1]), float(np.sqrt(radius ** 2 - dz ** 2)),
                                       fill=False, ec=INK2, lw=0.9, ls='-.',
                                       label=f'reach limit (top view at z = {z:.2f} m, '
                                             f'side view at y = 0)'))
    ax_top.add_patch(mp.Circle((0, 0), region.keepout_radius, fill=False, ec='#c0c0c0', lw=0.8,
                               ls=':', label='keep-out radius'))
    ax_top.plot(0, 0, 's', ms=7, color=INK, label='robot base')
    ax_top.plot([], [], 'o', ms=5, mfc='white', mec=INK2, mew=1.4, label='start of the path')
    ax_top.plot([], [], '|', ms=7, color=INK2, mew=1.2, label='phase change')
    ax_side.plot([0, 0], [0, 0.10], color=INK, lw=3)
    ax_side.plot(0, 0, 's', ms=7, color=INK)
    ax_top.set_xlim(-0.05, 1.0)
    ax_top.set_ylim(-0.55, 0.55)
    ax_top.set_xlabel('x, forward from the robot (m)')
    ax_top.set_ylabel('y, left (m)')
    ax_top.set_title('Top view (person at +x)')
    ax_side.set_xlim(-0.05, 1.0)
    ax_side.set_ylim(-0.02, 0.62)
    ax_side.set_xlabel('x, forward from the robot (m)')
    ax_side.set_ylabel('z, up (m)')
    ax_side.set_title('Side view')
    handles, labels = ax_top.get_legend_handles_labels()
    keep = dict(zip(labels, handles))
    ncol = 3
    legend_rows = -(-len(keep) // ncol)
    fig_h = fig.get_size_inches()[1]
    gs.update(top=0.965 - (legend_rows * 0.165 + 0.30) / fig_h)
    fig.legend(keep.values(), keep.keys(), loc='upper center', ncol=ncol, frameon=False,
               fontsize=7.5, bbox_to_anchor=(0.5, 0.965))

    first = data[0]
    for e in first[1].events:
        if 0 <= e['t'] <= first[7]:
            for ax in [ax_v] + ([ax_t] if ax_t is not None else []):
                ax.axvline(e['t'], color='#c0c0c0', lw=0.7, ls='--', zorder=0)
            ax_v.annotate(label_of(e), (e['t'], 1.0), xycoords=('data', 'axes fraction'),
                          rotation=90, fontsize=6.5, color=INK2, va='top', ha='right')
    for seed, r, ts, p, v, turn, w, end in data:
        k = seeds.index(seed)
        ax_v.plot(ts, v, color=SEED_COLORS[k], ls=SEED_STYLES[k], lw=1.4)
        if ax_t is not None:
            ax_t.plot(ts, np.degrees(turn), color=SEED_COLORS[k], ls=SEED_STYLES[k], lw=1.4)
    ax_v.set_ylabel('hand speed (m/s)')
    ax_v.set_title(f'Speed (phase marks of seed {seeds[0]})')
    ax_v.grid(color=GRID, lw=0.6)
    ax_v.set_ylim(bottom=0)
    if ax_t is not None:
        ax_t.set_ylabel('turn from rest (°)')
        ax_t.set_title('Hand turn from its rest orientation')
        ax_t.grid(color=GRID, lw=0.6)
        ax_t.set_ylim(bottom=0)
        ax_t.set_xlabel('scenario time (s)')
    else:
        ax_v.set_xlabel('scenario time (s)')
    fig.suptitle(f"{name}: {spec.get('purpose', '')}", x=0.01, ha='left', y=1.0,
                 fontsize=10, fontweight='bold', color=INK)
    fig.savefig(out / f'{name}.png', dpi=110, bbox_inches='tight', facecolor='white')
    plt.close(fig)
    return [{'seed': seed, 'end_time': round(end, 2),
             'events': [{'t': round(e['t'], 3), 'event': label_of(e)} for e in r.events]}
            for seed, r, ts, p, v, turn, w, end in data]


def stats(name, regions, n):
    spec = load(SCENARIOS / f'{name}.yaml')
    rows = []
    for seed in range(n):
        r = resolve(spec, seed, regions)
        ts, p, v, turn, w, end = sample(r)
        t_wd = min([e['t'] for e in r.events if label_of(e) == 'withdraw'] + [end])
        before = ts < t_wd
        rows.append((end, np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)), v[before].max(),
                     v[~before].max() if (~before).any() else 0.0,
                     np.degrees(turn.max()), w.max(), r.attempt))
    a = np.array(rows)

    def span(col, nd):
        lo, hi = a[:, col].min(), a[:, col].max()
        return [round(float(lo), nd), round(float(hi), nd)]

    transfer, start_in_rest, withdraw_to_rest, targets = region_use(spec)
    return {'class': spec.get('class'), 'purpose': spec.get('purpose'),
            'region': spec.get('region', 'default'),
            'uses_transfer_region': transfer, 'start_in_rest_region': start_in_rest,
            'withdraw_to_rest_region': withdraw_to_rest, 'fixed_reach_targets': targets,
            'fixed_start': [float(v) for v in spec['rest']]
            if isinstance(spec.get('rest'), (list, tuple)) else None,
            'seeds': n,
            'duration_s': span(0, 2), 'path_m': span(1, 2),
            'peak_speed_before_withdraw_mps': span(2, 2), 'peak_speed_withdraw_mps': span(3, 2),
            'peak_turn_deg': span(4, 1), 'peak_turn_speed_radps': span(5, 2),
            'max_draw_attempts': int(a[:, 6].max())}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('scenarios', nargs='*')
    ap.add_argument('--out', default=str(SCENARIOS / 'plots'))
    ap.add_argument('--seeds', type=int, nargs='+', default=[1, 2])
    ap.add_argument('--stat-seeds', type=int, default=20)
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    regions = load_regions(SCENARIOS / 'regions.yaml')
    names = args.scenarios or sorted(p.stem for p in SCENARIOS.glob('*.yaml')
                                     if p.stem != 'regions')
    facts = {}
    for name in names:
        facts[name] = {'plotted': plot(name, regions, args.seeds, out),
                       **stats(name, regions, args.stat_seeds)}
        print(name, facts[name]['duration_s'], facts[name]['peak_speed_before_withdraw_mps'])
    (out / 'facts.json').write_text(json.dumps(facts, indent=1))


if __name__ == '__main__':
    main()
