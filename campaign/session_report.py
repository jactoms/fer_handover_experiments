#!/usr/bin/env python3
"""
Write the tables of a robot session into a Markdown file, from the recorded data.

Collects everything recorded since --since: friction tests (joint_friction), delay sweeps
(follow_delay), handover series of real_series.py (<prefix>_summary.csv, with the drift from the
true pose by real_drift.py), session bags and the late cycles in the launch logs. Everything below
the marker line in the file is written again on every call; the text above it is kept, so notes
go there. Reads only; run it after each test, on the host or in the container:

    python3 -s campaign/session_report.py --since "2026-12-23 18:00" docs/2026-12-23_Results.md
"""
import argparse
import csv
import datetime
import glob
import json
import os
import re

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
REAL = os.path.join(REPO, 'results', 'real')
MARKER = '<!-- tables below: written by campaign/session_report.py, do not edit -->'
FRICTION = (('friction', 'Friction, Nm'), ('damping', 'Damping, Nm·s/rad'),
            ('inertia', 'Inertia, kg m²'), ('offset', 'Offset, Nm'), ('slope', 'Slope, Nm/rad'),
            ('rms', 'Fit error, Nm'), ('creep_percent', 'Creep, %'))


def table(head, rows):
    def cell(v):
        if v is None:
            return '-'
        return f'{v:.3f}' if isinstance(v, float) else str(v)
    return ['| ' + ' | '.join(head) + ' |', '|' + '---|' * len(head)] + [
        '| ' + ' | '.join(cell(v) for v in row) + ' |' for row in rows] + ['']


def friction_runs(since):
    out, summary = [], []
    for path in sorted(glob.glob(os.path.join(REAL, 'joint_friction', '*', 'run.json'))):
        with open(path) as f:
            run = json.load(f)
        if started(run) < since:
            continue
        name = os.path.basename(os.path.dirname(path))
        a = run['args']
        done = sum(t.get('done', False) for t in run['tests'])
        planned = len(a['poses']) * len(a['joints']) * a['passes']
        out += [f'### Friction and inertia: `{name}`', '',
                f"Poses {', '.join(a['poses'])}; speeds {a['speeds']} rad/s; {a['passes']} "
                f'pass(es); {done} of {planned} joint runs finished.', '']
        results = run.get('results')
        summary.append((name, f'{done} of {planned} joint runs',
                        'yes' if results else 'not analysed yet'))
        if not results:
            out += ['Not analysed yet.', '']
            continue
        good = [r for r in results if not r.get('failed')]
        rows = [(r['joint'], r['pose'], r['pass'], *(r[k] for k, _ in FRICTION))
                for r in sorted(good, key=lambda r: (r['joint'], a['poses'].index(r['pose']),
                                                     r['pass']))]
        out += table(('Joint', 'Pose', 'Pass', *(t for _, t in FRICTION)), rows)
        for r in results:
            if r.get('failed'):
                out += [f"Not enough motion: {r['pose']}, pass {r['pass']}, joint {r['joint']}.", '']
        passes = sorted({r['pass'] for r in good})
        rows = []
        for j in sorted({r['joint'] for r in good}):
            row = [j]
            for key in ('friction', 'damping', 'inertia'):
                row += [float(np.median([r[key] for r in good
                                         if r['joint'] == j and r['pass'] == p])) for p in passes]
            rows.append(row)
        out += ['Median over the poses:', '']
        out += table(['Joint'] + [f'{k}, pass {p}' for k in ('Friction', 'Damping', 'Inertia')
                                  for p in passes], rows)
        if sorted(a['joints']) == list(range(1, 8)) and len(rows) == 7:
            n = len(passes)
            out += ['```']
            for i, p in enumerate(passes):
                out.append(f'# pass {p}')
                out.append('FER_SIM_DAMPING=' + ','.join(f'{r[1 + n + i]:.2f}' for r in rows)
                           + ' FER_SIM_FRICTION=' + ','.join(f'{r[1 + i]:.2f}' for r in rows))
            out += ['```', '']
    return out, summary


def delay_runs(since):
    out, summary = [], []
    for path in sorted(glob.glob(os.path.join(REAL, 'follow_delay', '*', 'run.json'))):
        with open(path) as f:
            run = json.load(f)
        if started(run) < since:
            continue
        name = os.path.basename(os.path.dirname(path))
        a = run['args']
        rows, keys = [], None
        for c in run.get('conditions', []):
            median = (c.get('analysis') or {}).get('median') or {}
            keys = keys or list(median)
            rows.append((f"{100 * c['amplitude']:.0f} cm", c['speed_scaling'],
                         len((c.get('analysis') or {}).get('steps', [])),
                         'yes' if c.get('settled') else 'NO', *(median.get(k) for k in keys)))
        planned = len(a['amplitudes']) * len(a['speed_scalings'])
        summary.append((name, f"{len(rows)} of {planned} conditions, axis {a['axis']}", 'yes'))
        out += [f'### Delay sweep: `{name}`', '',
                f"Axis {a['axis']}, centre {a['center']} m, {a['steps']} steps of {a['hold']} s, "
                f"profile {run.get('profile')}. Medians per condition, in s (`past` in mm).", '']
        out += table(('Step', 'Speed', 'Steps', 'Settled', *(keys or [])), rows)
    return out, summary


def handover_runs(since):
    import sys
    sys.path.insert(0, HERE)
    from real_drift import analyse
    out, summary = [], []
    for path in sorted(glob.glob(os.path.join(REAL, '*_summary.csv')), key=os.path.getmtime):
        if os.path.getmtime(path) < since.timestamp():
            continue
        prefix = os.path.basename(path)[:-len('_summary.csv')]
        with open(path) as f:
            runs = list(csv.DictReader(f))
        rows, groups = [], {}
        for r in runs:
            clean = r['clean'] == 'True'
            drift = speed = None
            recording = os.path.join(REAL, r['recording'])
            if clean and os.path.exists(recording):
                try:
                    d = analyse(recording)
                except Exception as e:  # one bad recording must not lose the report
                    d, r['note'] = None, f"{r['note']} drift: {type(e).__name__}".strip()
                if d:
                    drift, speed = float(d['drift']), float(d['speed'])
                    groups.setdefault(re.sub(r'_\d+$', '', r['name']), []).append(drift)
            rows.append((r['time'], r['name'], 'yes' if clean else 'NO', r['outcome'],
                         None if drift is None else f'{drift:.1f}',
                         None if speed is None else f'{speed:.0f}', r['at_most_mm'] or None,
                         r['at_end_mm'] or None, r['arm_age_max_ms'] or None,
                         r['overruns'] or None, r['note']))
        summary.append((f'{prefix}_*', f'{sum(r[2] == "yes" for r in rows)} clean of '
                        f'{len(rows)} runs', 'yes'))
        out += [f'### Handover series: prefix `{prefix}`', '',
                'Drift: from the true pose after the last stop (`real_drift.py`), speed: the arm at '
                'that stop; "at most" and "end": the status lines of `handover_real.py`.', '']
        out += table(('Time', 'Run', 'Clean', 'Follow', 'Drift, mm', 'Speed, mm/s', 'At most, mm',
                      'End, mm', 'Arm data age, ms', 'Late cycles', 'Note'), rows)
        if groups:
            out += table(('Group', 'Runs', 'Drift mean, mm', 'Smallest', 'Largest'),
                         [(g, len(v), *(f'{x:.1f}' for x in (np.mean(v), min(v), max(v))))
                          for g, v in groups.items()])
    return out, summary


def bags(since, folder):
    rows = []
    for path in sorted(glob.glob(os.path.join(folder, '*')), key=os.path.getctime):
        files = glob.glob(os.path.join(path, '*'))
        if not files or max(map(os.path.getmtime, files)) < since.timestamp():
            continue
        size = f'{sum(map(os.path.getsize, files)) / 1e9:.2f} GB'
        length = 'still recording, or not closed'
        meta = os.path.join(path, 'metadata.yaml')
        if os.path.exists(meta):
            with open(meta) as f:
                found = re.search(r'duration:\s*\n\s*nanoseconds: (\d+)', f.read())
            length = f'{int(found.group(1)) / 6e10:.1f} min' if found else '?'
        rows.append((os.path.basename(path), length, size))
    return (['### Session bags (only on the Orin)', '', f'Folder `{os.path.basename(folder)}`.', '']
            + table(('Bag', 'Length', 'Size'), rows)) if rows else []


def late_cycles(since, folder):
    rows = []
    for path in sorted(glob.glob(os.path.join(folder, '*', 'launch.log'))
                       + glob.glob(os.path.join(folder, 'handover_real_*.log'))):
        if os.path.getmtime(path) < since.timestamp():
            continue
        late, errors, first, last = 0, 0, None, None
        with open(path, errors='ignore') as f:
            for line in f:
                late += 'Overrun detected' in line
                errors += bool(re.search(r'motion aborted by reflex|communication_constraints|'
                                         r'command error state', line))
                stamp = re.search(r'\b(1[0-9]{9})\.[0-9]+', line)
                if stamp:
                    last = int(stamp.group(1))
                    first = first or last
        if first and 'handover_robot' in open(path, errors='ignore').read(200000):
            clock = [datetime.datetime.fromtimestamp(t).strftime('%H:%M') for t in (first, last)]
            name = os.path.basename(path)
            rows.append((os.path.basename(os.path.dirname(path)) if name == 'launch.log' else name,
                         f'{clock[0]}-{clock[1]}', late, errors))
    return (['### Late cycles and robot errors, per start of the robot programs', '']
            + table(('Log', 'First to last line', 'Late cycles', 'Robot errors'), rows)
            ) if rows else []


def started(run):
    return datetime.datetime.strptime(run['started'], '%Y%m%d_%H%M%S')


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    p.add_argument('file', help='Markdown file, e.g. docs/2026-12-23_Results.md')
    p.add_argument('--since', required=True, help='"YYYY-MM-DD HH:MM", local time')
    p.add_argument('--bags', default='', help='folder of the session bags; default '
                   '../bags_<date of --since> next to this repository')
    p.add_argument('--logs', default='', help='log folder of fer_ros2')
    args = p.parse_args()
    since = datetime.datetime.strptime(args.since, '%Y-%m-%d %H:%M')
    folder = args.bags or os.path.join(os.path.dirname(REPO), f'bags_{since:%Y%m%d}')
    logs = args.logs or next((d for d in (os.path.join(os.path.dirname(os.path.dirname(REPO)), n)
                                          for n in ('log', 'logs')) if os.path.isdir(d)), '')
    text, overview = [], []
    for part in (friction_runs, delay_runs, handover_runs):
        lines, summary = part(since)
        text += lines
        overview += summary
    head = [MARKER, '', f'Tables written {datetime.datetime.now():%d %B %Y, %H:%M}, data since '
            f'{args.since}.', '', '## All runs', '']
    head += table(('Recording', 'What', 'Analysed'), overview)
    text = head + ['## Tables', ''] + text + bags(since, folder) + late_cycles(since, logs)
    notes = f'# Robot session, {since:%d %B %Y}\n\n'
    if os.path.exists(args.file):
        with open(args.file) as f:
            before, marker, _ = f.read().partition(MARKER)
        if not marker:
            raise SystemExit(f'{args.file} has no marker line: not touched')
        notes = before
    with open(args.file, 'w') as f:
        f.write(notes + '\n'.join(text).rstrip() + '\n')
    print(f'{args.file}: {len(overview)} recording(s)')


if __name__ == '__main__':
    main()
