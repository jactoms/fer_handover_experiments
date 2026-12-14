#!/bin/bash
# Lost-hand test: the tracker stops sending measurements in the middle of a handover. Does Follow
# notice and stop, and how fast?
#
# As run.sh (dev container, both workspaces sourced, no other robot stack), for each line of the
# list "<scenario> <seconds after the scenario start>": start the demo with end_on_release:=false,
# wait until the scenario has run that long, then freeze the fault injector (SIGSTOP: its process
# stays, but no measurement comes any more, as when a camera loses the hand for good), and record
# with probe.py. The recording's 'meas' ends at the loss; Follow's reaction is in the log
# (status, how it ended) and in the gripper's path ('tcp').
#
#   bash campaign/lost_hand.sh <name> <list> <out folder> [extra launch arguments...]
#   bash campaign/lost_hand.sh lost campaign/lists/lost.txt results
set -u
NAME=$1; LIST=$2; OUT=$3; shift 3
HERE="$(cd "$(dirname "$0")" && pwd)"
LAUNCH=${LAUNCH:-handover_demo.launch.py}
SEEDS=${SEEDS:-1}
MAX_LOAD=${MAX_LOAD:-5}
mkdir -p "$OUT/runs" "$OUT/logs"

while read -r SCEN AT EXTRA; do
  [ -z "$SCEN" ] && continue
  case $SCEN in \#*) continue;; esac
  for SEED in $SEEDS; do
    TAG=${NAME}_${SCEN}_at${AT/./p}_${SEED}
    [ -f "$OUT/runs/$TAG.npz" ] && continue
    for _ in $(seq 1 60); do
      awk -v l="$(cut -d' ' -f1 /proc/loadavg)" -v m="$MAX_LOAD" 'BEGIN { exit !(l < m) }' && break
      sleep 5
    done
    LOG=$OUT/logs/$TAG.log
    # shellcheck disable=SC2086
    setsid ros2 launch fer_handover_demo "$LAUNCH" bringup:=light scenario:="$SCEN" \
      seed:="$SEED" log_level:=info end_on_release:=false $EXTRA "$@" > "$LOG" 2>&1 &
    PGID=$!
    python3 "$HERE/probe.py" "$OUT/runs/$TAG.npz" > "$OUT/logs/$TAG.probe" 2>&1 &
    PROBE=$!
    for _ in $(seq 1 1200); do
      command grep -q "hand_sim: scenario '$SCEN' started" "$LOG" && break
      sleep 0.1
    done
    sleep "$AT"
    FAULTS=$(pgrep -g "$PGID" -f hand_faults | head -1)
    if [ -n "$FAULTS" ]; then
      kill -STOP "$FAULTS"
      echo "$TAG: tracker frozen ${AT} s after the scenario start (pid $FAULTS)" >> "$LOG"
    else
      echo "$TAG: no fault injector found (faults off?)" >> "$LOG"
    fi
    wait "$PROBE"
    for _ in $(seq 1 30); do
      command grep -q "handover_demo.*: done" "$LOG" && break
      sleep 1
    done
    echo "$TAG: $(tail -1 "$OUT/logs/$TAG.probe") | $(command grep -oE 'Follow ended \([^)]*\)' "$LOG" | tail -1)"
    kill -INT -- -"$PGID" 2>/dev/null; sleep 8
    kill -KILL -- -"$PGID" 2>/dev/null; sleep 2
    # Fast DDS leaves its shared-memory files behind when a run is killed; in a container
    # used only for the campaign, CLEAN_SHM=1 removes them (a full /dev/shm breaks later runs)
    [ "${CLEAN_SHM:-0}" = 1 ] && rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
  done
done < "$LIST"
echo "lost-hand test $NAME finished"
