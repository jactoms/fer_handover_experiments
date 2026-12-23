#!/usr/bin/env python3
"""
Run the A3 series on the real robot without typing: start handover_real.py, record every run.

For each block: start handover_real.py with the block's options, wait for its menu; for each run
start probe.py, type `r`, wait for the run's end ("control loop overruns in this run"), let the
probe finish, read the summary, check the run in the launch log; menu commands (`s N4`,
`mode full`) between the runs; `q` at the end of the block. Then the next block.

Stops everything and reports when:
  - a W1 run moved clearly more than --stop-mm (default 60) after the stop ("at most ... mm")
  - Follow did not end CANCELLED (the normal end), "no handover", or the robot launch ended
  - a run is not clean twice in a row (hand lost during the run), see below
A run with "hand lost" between the hand's start and the target's release is not clean: it is
repeated (at most --retries times) under the same name; its recording is kept as <name>_bad<k>.
Ctrl+C cancels the motion (as in handover_real.py) and stops everything.
Reflex at a block's start (before anything moves; the platform's ros2_control_node crashes when
the robot programs stop, and the robot is then sometimes in Reflex at the next start): the
driver's error recovery is called once (--recover), the programs are stopped and the block starts
again. A Reflex during a run stops everything.
Homing that fails at a block's first run (MoveIt's scene not complete right after the start: a
start state "in collision" that the arm is not in) is tried once more after 15 s. Each block ends
with homing (`h`), so the next block starts from home.

Runs whose recording already exists are skipped, so a stopped series continues where it stopped.
Output, next to the recordings in results/real/: <prefix>_summary.csv (one row per run) and
<prefix>_terminal_<time>.txt (everything handover_real.py printed). Someone must stay at the
emergency stop while it runs: the program cannot see the workspace.

    python3 campaign/real_series.py                      # all blocks
    python3 campaign/real_series.py --blocks 1           # only block 1
    python3 campaign/real_series.py --dry-run            # show the plan, move nothing
    python3 campaign/real_series.py --blocks 4 --prefix D5   # a change against A3

In the dev container, with both workspaces sourced, from the repository's root folder.
"""
import argparse
import csv
import datetime
import os
import queue
import re
import signal
import subprocess
import sys
import threading
import time

COMMON = ['--robot-ip', '172.16.0.2', '--follow-speed', '0.2', '--orientation-mode', 'hold',
          '--variant', 'v1', '--debug', '--no-rviz']

# (block, options for handover_real.py, steps); a step is ('cmd', menu line) or
# ('run', name stem, count, is a W1 run with the stop rule)
BLOCKS = [
    (1, ['--scenario', 'W1', '--no-meet-hand'], [
        ('run', 'W1_off', 10, True),
    ]),
    (2, ['--scenario', 'W1'], [
        ('run', 'W1_on', 3, True),
        ('cmd', 's N4'), ('run', 'N4_hold', 3, False),
        ('cmd', 'mode full'), ('run', 'N4_full', 3, False),
        ('cmd', 'mode hold'), ('cmd', 's W2'), ('run', 'W2', 3, False),
        ('cmd', 's R5'), ('run', 'R5', 1, False),
    ]),
    (3, ['--scenario', 'W1', '--tcp-source', 'tf'], [
        ('run', 'W1_tf', 3, True),
        ('cmd', 's N4'), ('run', 'N4_tf', 3, False),
        ('cmd', 's C5'), ('run', 'C5_tf', 3, False),
    ]),
    # A change against A3 (run with --prefix, e.g. D5): N4, W1 with the stop rule, C5; joints.
    (4, ['--scenario', 'N4'], [
        ('run', 'N4_hold', 3, False),
        ('cmd', 's W1'), ('run', 'W1_on', 3, True),
        ('cmd', 's C5'), ('run', 'C5', 3, False),
    ]),
    # More seeds and scenarios (to-do C3), also as data to compare the simulation with.
    (5, ['--scenario', 'N4'], [
        ('cmd', 'seed 2'), ('run', 'N4_s2', 3, False),
        ('cmd', 'seed 3'), ('run', 'N4_s3', 3, False),
        ('cmd', 's W1'), ('cmd', 'seed 2'), ('run', 'W1_s2', 3, True),
        ('cmd', 'seed 1'), ('cmd', 's R6'), ('run', 'R6', 3, False),
        ('cmd', 's N1'), ('run', 'N1', 2, False),
        ('cmd', 's R7'), ('run', 'R7', 2, False),
        ('cmd', 's L1'), ('run', 'L1', 2, False),
        ('cmd', 's C9'), ('run', 'C9', 2, False),
    ]),
    # Speed 0.3. W1 last: its stop rule may end the series there, which is then the result.
    (6, ['--scenario', 'N4'], [
        ('cmd', 'speed 0.3'), ('run', 'N4_v03', 3, False),
        ('cmd', 's W1'), ('run', 'W1_v03', 3, True),
    ]),
    # The C2 fix (exit_stop_distance 0.05 in hand_estimator.yaml) against the F runs.
    (7, ['--scenario', 'W1'], [
        ('run', 'W1_on', 3, True),
        ('cmd', 's N4'), ('run', 'N4_hold', 3, False),
        ('cmd', 's W2'), ('run', 'W2', 3, False),
        ('cmd', 's C5'), ('run', 'C5', 3, False),
    ]),
    # Speed 0.3, the scenarios block 6 leaves out.
    (8, ['--scenario', 'W2'], [
        ('cmd', 'speed 0.3'), ('run', 'W2_v03', 3, False),
        ('cmd', 's C5'), ('run', 'C5_v03', 3, False),
        ('cmd', 's R6'), ('run', 'R6_v03', 3, False),
        ('cmd', 's R7'), ('run', 'R7_v03', 2, False),
        ('cmd', 's R5'), ('run', 'R5_v03', 1, False),
    ]),
]

RUN_END = re.compile(r'control loop overruns in this run: (\d+)')
REFLEX = re.compile(r'Reflex|command error state')
NO_RUN = re.compile(r'no handover|the robot launch ended|Traceback')
LOG_PATH = re.compile(r'^log: (\S+)')
STAMP = re.compile(r'\[(1[0-9]{9}\.[0-9]+)\]')


class Stop(Exception):
    """End the series."""


class Reflex(Exception):
    """The robot is in Reflex."""


class Handover:
    """handover_real.py as a child process: lines out, menu lines in."""

    def __init__(self, command, terminal):
        self.terminal = terminal
        self.lines = queue.Queue()
        self.log_path = None
        self.process = subprocess.Popen(
            command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, bufsize=1, start_new_session=True)
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.process.stdout:
            self.terminal.write(line)
            self.terminal.flush()
            sys.stdout.write(line)
            sys.stdout.flush()
            match = LOG_PATH.search(line)
            if match:
                self.log_path = match.group(1)
            self.lines.put(line)
        self.lines.put(None)

    def send(self, text):
        self.terminal.write(f'>>> {text}\n')
        print(f'>>> {text}', flush=True)
        self.process.stdin.write(text + '\n')
        self.process.stdin.flush()

    def wait_for(self, pattern, timeout, collect=None, reflex=False):
        """
        Return the first line matching pattern; raise Stop on timeout, end or NO_RUN.

        reflex: raise Reflex at the first line that reports one (a block's start).
        """
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                raise Stop(f'no "{pattern.pattern}" within {timeout:.0f} s')
            try:
                line = self.lines.get(timeout=left)
            except queue.Empty:
                continue
            if line is None:
                raise Stop('handover_real.py ended')
            if collect is not None:
                collect.append(line)
            if reflex and REFLEX.search(line):
                raise Reflex(line.strip())
            if pattern.search(line):
                return line
            if NO_RUN.search(line):
                raise Stop(f'handover_real.py: {line.strip()}')

    def interrupt(self):
        """Ctrl+C for the child: cancels a running motion."""
        if self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)

    def stop(self, timeout=60.0):
        if self.process.poll() is None:
            try:
                self.send('q')
            except (BrokenPipeError, OSError):
                pass
            try:
                self.process.wait(timeout)
            except subprocess.TimeoutExpired:
                self.interrupt()
                self.process.wait(10.0)


def log_events(path, since):
    """Return (kind, time) of the hand start, stop, release and hand-lost events after since."""
    events = []
    if not path or not os.path.exists(path):
        return events
    kinds = (("scenario '", 'started', 'start'), ('stopped (hand', '', 'stopped'),
             ('tracking (released', '', 'released'), ('hand lost', '', 'lost'))
    with open(path, errors='ignore') as f:
        for line in f:
            match = STAMP.search(line)
            if not match or float(match.group(1)) < since:
                continue
            for a, b, kind in kinds:
                if a in line and (not b or line.rstrip().endswith(b)):
                    events.append((kind, float(match.group(1))))
    return events


def judge(events):
    """Return (clean, stop->release in s or None, note) of one run's events."""
    starts = [t for k, t in events if k == 'start']
    if not starts:
        return False, None, 'no hand start in the log'
    t0 = starts[-1]
    stops = [t for k, t in events if k == 'stopped' and t > t0]
    releases = [t for k, t in events if k == 'released' and t > t0]
    end = releases[0] if releases else float('inf')
    lost = [t for k, t in events if k == 'lost' and t0 < t < end]
    gap = releases[0] - stops[0] if stops and releases and releases[0] > stops[0] else None
    if lost:
        return False, gap, f'hand lost at +{lost[0] - t0:.2f} s'
    return True, gap, ''


def summary(lines):
    """Return the numbers of one run's summary printed by handover_real.py (--debug)."""
    text = ''.join(lines)

    def number(pattern):
        match = re.search(pattern, text)
        return int(match.group(1)) if match else None
    outcome = re.search(r'Follow: ([A-Z_]+)', text)
    return {'at_most_mm': number(r'at most +(\d+) mm on the way'),
            'at_end_mm': number(r'arm at the end +(\d+) mm'),
            'closest_mm': number(r'closest to the goal: (\d+) mm'),
            'arm_age_max_ms': number(r'arm: top speed .*?oldest data +(\d+) ms'),
            'overruns': number(r'control loop overruns in this run: (\d+)'),
            'outcome': outcome.group(1) if outcome else ''}


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[1])
    ap.add_argument('--blocks', default='1,2,3', help='blocks to run, e.g. 1 or 2,3')
    ap.add_argument('--prefix', default='A3', help='name prefix of the recordings')
    ap.add_argument('--out', default='results/real', help='folder of the recordings')
    ap.add_argument('--stop-mm', type=float, default=60.0, help='W1 stop rule, mm')
    ap.add_argument('--retries', type=int, default=2, help='repeats of a run that is not clean')
    ap.add_argument('--recover', default='ros2 service call '
                    '/fer_error_recovery_service_server/error_recovery '
                    'franka_msgs/srv/ErrorRecovery {}',
                    help='error recovery command, called once when a block starts in Reflex')
    ap.add_argument('--dry-run', action='store_true', help='show the plan, start nothing')
    ap.add_argument('--yes', action='store_true', help='skip the safety question')
    ap.add_argument('--handover', default='ros2 run fer_handover_demo handover_real.py',
                    help='command of handover_real.py (for tests)')
    ap.add_argument('--probe', default='python3 campaign/probe.py {out} --wall-time '
                    '--measurement-topic /hand_sim/pose --joints-topic /fer/joint_states',
                    help='probe command, {out} = the .npz file (for tests)')
    args = ap.parse_args()
    wanted = {int(b) for b in args.blocks.split(',')}
    blocks = [b for b in BLOCKS if b[0] in wanted]
    os.makedirs(args.out, exist_ok=True)

    plan = []
    for number, options, steps in blocks:
        for step in steps:
            if step[0] == 'run':
                for i in range(1, step[2] + 1):
                    name = f'{args.prefix}_{step[1]}_{i:02d}'
                    done = os.path.exists(os.path.join(args.out, name + '.npz'))
                    plan.append((number, name, done))
    todo = [p for p in plan if not p[2]]
    print(f'{len(plan)} runs in blocks {sorted(wanted)}, {len(todo)} still to do '
          f'(about {len(todo) * 45 / 60:.0f} min)')
    for number, name, done in plan:
        print(f'  block {number}  {name}{"  (done, skipped)" if done else ""}')
    if args.dry_run or not todo:
        return 0
    if not args.yes:
        answer = input('THE ARM MOVES without further questions. Nobody within reach, someone at '
                       'the emergency stop, Desk minimised? Type yes: ')
        if answer.strip().lower() != 'yes':
            print('not started')
            return 1

    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M')
    terminal = open(os.path.join(args.out, f'{args.prefix}_terminal_{stamp}.txt'), 'a')
    csv_path = os.path.join(args.out, f'{args.prefix}_summary.csv')
    fields = ['time', 'block', 'name', 'clean', 'note', 'stop_to_release_s', 'at_most_mm',
              'at_end_mm', 'closest_mm', 'arm_age_max_ms', 'overruns', 'outcome', 'recording']
    new_csv = not os.path.exists(csv_path)
    table = open(csv_path, 'a', newline='')
    writer = csv.DictWriter(table, fieldnames=fields)
    if new_csv:
        writer.writeheader()
    rows = []
    handover = None
    reason = 'all runs done'
    try:
        for number, options, steps in blocks:
            if all(done for b, _, done in plan if b == number):
                continue
            print(f'\n=== block {number}: handover_real.py {" ".join(options)}', flush=True)
            for start in range(2):
                handover = Handover(args.handover.split() + options + COMMON, terminal)
                try:
                    handover.wait_for(re.compile(r'^ready\.'), 150.0, reflex=True)
                    break
                except Reflex as reflex:
                    if start:
                        raise Stop(f'block {number} starts in Reflex again: {reflex}')
                    print(f'\n*** Reflex at the start of block {number}: error recovery, then '
                          'the block starts again', flush=True)
                    terminal.write('\n*** Reflex at the start: error recovery\n')
                    time.sleep(2.0)  # the recovery service comes up with the hardware
                    result = subprocess.run(args.recover.split(), capture_output=True,
                                            text=True, timeout=60)
                    print(result.stdout.strip()[-300:], flush=True)
                    handover.interrupt()
                    try:
                        handover.process.wait(60.0)
                    except subprocess.TimeoutExpired:
                        handover.stop()
                    handover = None
                    time.sleep(10.0)
            home_retried = False
            for step in steps:
                if step[0] == 'cmd':
                    handover.send(step[1])
                    time.sleep(1.0)
                    continue
                _, stem, count, stop_rule = step
                for i in range(1, count + 1):
                    name = f'{args.prefix}_{stem}_{i:02d}'
                    final = os.path.join(args.out, name + '.npz')
                    if os.path.exists(final):
                        continue
                    for attempt in range(args.retries + 1):
                        try:
                            row = run_once(args, handover, number, name, final)
                        except Stop as stop:
                            if 'without home' not in str(stop) or home_retried:
                                raise
                            home_retried = True
                            print(f'\n*** {name}: homing failed right after the start; again '
                                  'in 15 s', flush=True)
                            terminal.write('\n*** homing failed after the start: again\n')
                            time.sleep(15.0)
                            row = run_once(args, handover, number, name, final)
                        writer.writerow(row)
                        table.flush()
                        rows.append(row)
                        print(f'--- {name}: at most {row["at_most_mm"]} mm, overruns '
                              f'{row["overruns"]}, {row["outcome"]}, '
                              f'{"clean" if row["clean"] else "NOT CLEAN: " + row["note"]}',
                              flush=True)
                        if row['outcome'] != 'CANCELLED':
                            raise Stop(f'{name}: Follow ended {row["outcome"] or "unknown"}')
                        if stop_rule and row['at_most_mm'] is not None and \
                                row['at_most_mm'] > args.stop_mm:
                            raise Stop(f'{name}: {row["at_most_mm"]} mm after the stop, above '
                                       f'{args.stop_mm:.0f} mm (A3 stop rule, see A5)')
                        if row['clean']:
                            break
                        bad = os.path.join(args.out, f'{name}_bad{attempt + 1}.npz')
                        if os.path.exists(final):
                            os.replace(final, bad)
                    else:
                        raise Stop(f'{name}: not clean {args.retries + 1} times')
            handover.send('h')
            try:
                handover.wait_for(re.compile(r'home: '), 120.0)
            except Stop as stop:
                print(f'(homing at the end of block {number}: {stop})', flush=True)
            handover.stop()
            handover = None
            time.sleep(10.0)  # the robot programs are down before the next block starts
    except Stop as stop:
        reason = f'STOPPED: {stop}'
    except KeyboardInterrupt:
        reason = 'STOPPED by Ctrl+C'
        if handover:
            handover.interrupt()
            time.sleep(2.0)
    finally:
        if handover:
            handover.stop()
        table.close()
        terminal.write(f'\n{reason}\n')
        terminal.close()
    print(f'\n{reason}')
    print(f'{"name":<16} {"clean":<6} {"at most":>8} {"end":>5} {"age":>5} {"overr.":>6}  note')
    for r in rows:
        print(f'{r["name"]:<16} {str(r["clean"]):<6} {str(r["at_most_mm"]):>8} '
              f'{str(r["at_end_mm"]):>5} {str(r["arm_age_max_ms"]):>5} {str(r["overruns"]):>6}  '
              f'{r["note"]}')
    print(f'summary: {csv_path}')
    return 0 if reason == 'all runs done' else 1


def run_once(args, handover, number, name, final):
    """Record one run; return its summary row."""
    probe = subprocess.Popen(args.probe.format(out=final).split(), stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True)
    time.sleep(3.0)  # the probe connects before the hand starts
    since = time.time() - 1.0
    lines = []
    handover.send('r')
    try:
        handover.wait_for(RUN_END, 180.0, collect=lines)
    except Stop:
        probe.send_signal(signal.SIGINT)
        raise
    try:
        out, _ = probe.communicate(timeout=60.0)
    except subprocess.TimeoutExpired:
        probe.send_signal(signal.SIGINT)
        out, _ = probe.communicate(timeout=15.0)
    print(out.strip(), flush=True)
    clean, gap, note = judge(log_events(handover.log_path, since))
    row = {'time': datetime.datetime.now().strftime('%H:%M:%S'), 'block': number, 'name': name,
           'clean': clean, 'note': note,
           'stop_to_release_s': None if gap is None else round(gap, 3),
           'recording': os.path.basename(final)}
    row.update(summary(lines))
    return row


if __name__ == '__main__':
    sys.exit(main())
