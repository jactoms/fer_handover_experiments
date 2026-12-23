#!/bin/bash
# Gap in the hand's data: the hand simulation is frozen in the middle of a scenario and goes on
# while the true hand has already left the workspace (to-do C2). Does the arm stop, or drive to the
# hand's last goal inside the workspace?
#
# As run.sh (container, both workspaces sourced, no other robot stack), one simulation at a time.
# For each line of the list "<scenario> <freeze at, s after the scenario start> <gap, s>": start the
# demo without tracker faults, freeze hand_sim_node (SIGSTOP), continue it (SIGCONT) after the gap,
# record with probe.py. The gap must stay below Follow's target_timeout (0.5 s), or Follow ends.
#
#   bash campaign/hand_gap.sh <name> <list> <out folder> [extra launch arguments...]
#   SEEDS="1 2 3" bash campaign/hand_gap.sh fix campaign/lists/gap.txt results \
#     handover_params_file:=$PWD/handover_fix.yaml
set -u
NAME=$1; LIST=$2; OUT=$3; shift 3
HERE="$(cd "$(dirname "$0")" && pwd)"
LAUNCH=${LAUNCH:-handover_demo.launch.py}
SEEDS=${SEEDS:-1}
MAX_LOAD=${MAX_LOAD:-5}
mkdir -p "$OUT/runs" "$OUT/logs"

while read -r SCEN AT GAP EXTRA; do
  [ -z "$SCEN" ] && continue
  case $SCEN in \#*) continue;; esac
  for SEED in $SEEDS; do
    TAG=${NAME}_${SCEN}_at${AT/./p}_gap${GAP/./p}_${SEED}
    [ -f "$OUT/runs/$TAG.npz" ] && continue
    for _ in $(seq 1 60); do
      awk -v l="$(cut -d' ' -f1 /proc/loadavg)" -v m="$MAX_LOAD" 'BEGIN { exit !(l < m) }' && break
      sleep 5
    done
    LOG=$OUT/logs/$TAG.log
    # shellcheck disable=SC2086
    setsid ros2 launch fer_handover_demo "$LAUNCH" bringup:=light scenario:="$SCEN" \
      seed:="$SEED" log_level:=info end_on_release:=false faults:=false $EXTRA "$@" \
      > "$LOG" 2>&1 < /dev/null &
    PGID=$!
    python3 "$HERE/probe.py" "$OUT/runs/$TAG.npz" > "$OUT/logs/$TAG.probe" 2>&1 < /dev/null &
    PROBE=$!
    for _ in $(seq 1 6000); do
      command grep -q "hand_sim: scenario '$SCEN' started" "$LOG" && break
      kill -0 "$PROBE" 2>/dev/null || break
      sleep 0.02
    done
    HAND=$(pgrep -g "$PGID" -f hand_sim_node | head -1)
    sleep "$AT"
    if [ -n "$HAND" ] && kill -STOP "$HAND"; then
      sleep "$GAP"
      kill -CONT "$HAND"
      echo "$TAG: hand simulation frozen ${AT} s after the scenario start for ${GAP} s" >> "$LOG"
    else
      echo "$TAG: hand simulation not found, no gap" | tee -a "$LOG"
    fi
    wait "$PROBE"
    for _ in $(seq 1 30); do
      command grep -q "handover_demo.*: done" "$LOG" && break
      sleep 1
    done
    echo "$TAG: $(command grep -oE 'handover_target: (stopped|tracking|hand lost)[^;:]*' "$LOG" | tr '\n' '|')"
    kill -INT -- -"$PGID" 2>/dev/null; sleep 8
    kill -KILL -- -"$PGID" 2>/dev/null; sleep 2
    [ "${CLEAN_SHM:-0}" = 1 ] && rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
  done
done < "$LIST"
echo "gap test $NAME finished"
