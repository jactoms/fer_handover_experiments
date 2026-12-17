#!/bin/bash
# Old-gripper-pose test: the robot's TF stops updating for a while in the middle of a handover, as
# when a lost DDS sample of /tf is resent only with the next heartbeat (Fast DDS: 3 s). Every TF
# listener then keeps returning the last gripper pose without an error. Does Follow brake and
# hold, and do handover_target and handover_settled ignore the old pose?
#
# As run.sh (dev container, both workspaces sourced, no other robot stack), for each line of the
# list "<scenario> <seconds after the scenario start>": start the demo with end_on_release:=false,
# wait until the scenario has run that long, then pause robot_state_publisher (SIGSTOP) for
# FREEZE seconds (default 3) and let it go on (SIGCONT), and record with probe.py. The probe's
# own TF freezes as well: its 'tcp_stamp' ages show the freeze, and the arm's true path during
# it is in the joint states ('joints'). Run once with the defaults and once with the check off
# (follow_tcp_timeout 0 through motion_server_params_file, gripper_timeout 0 through
# handover_params_file) to compare.
#
#   bash campaign/tf_freeze.sh <name> <list> <out folder> [extra launch arguments...]
#   bash campaign/tf_freeze.sh freeze campaign/lists/tf_freeze.txt results
set -u
NAME=$1; LIST=$2; OUT=$3; shift 3
HERE="$(cd "$(dirname "$0")" && pwd)"
LAUNCH=${LAUNCH:-handover_demo.launch.py}
SEEDS=${SEEDS:-1}
MAX_LOAD=${MAX_LOAD:-5}
FREEZE=${FREEZE:-3.0}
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
    RSP=$(pgrep -g "$PGID" -f robot_state_publisher | head -1)
    if [ -n "$RSP" ]; then
      kill -STOP "$RSP"
      echo "$TAG: robot_state_publisher paused ${AT} s after the scenario start for ${FREEZE} s (pid $RSP)" >> "$LOG"
      sleep "$FREEZE"
      kill -CONT "$RSP"
      echo "$TAG: robot_state_publisher continues" >> "$LOG"
    else
      echo "$TAG: no robot_state_publisher found" >> "$LOG"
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
echo "old-gripper-pose test $NAME finished"
