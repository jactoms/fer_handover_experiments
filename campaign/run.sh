#!/bin/bash
# Run a list of handover scenarios, each to its end, and record every run.
#
# In the fer_ros2 dev container, with the fer_ros2 workspace and this repository's workspace
# sourced, and no other robot stack running (the runs start and stop their own):
#
#   bash campaign/run.sh <name> <scenario list> <out folder> [extra launch arguments...]
#   bash campaign/run.sh after campaign/lists/all.txt results
#   LAUNCH=handover_demo_sim_dynamics.launch.py bash campaign/run.sh dyn campaign/lists/crossings.txt results
#   bash campaign/run.sh gain3 campaign/lists/gain.txt results motion_server_params_file:=$PWD/gain_3.yaml
#
# Each line of the list: a scenario, then optional launch arguments for it (e.g. "H2_wide
# workspace:=wide"). For every scenario and seed (SEEDS, default "1 2"): wait until the load is
# below MAX_LOAD (default 5), start the demo with end_on_release:=false (Follow keeps running
# after the release, so the whole scenario is measured; MuJoCo viewer and RViz open), record
# with probe.py, stop the demo. Output: <out>/runs/<name>_<scenario>_<seed>.npz and
# <out>/logs/<same>.log. Runs that already exist are skipped, so a stopped campaign continues.
# A scenario listed again with other arguments is recorded under its name plus the argument
# values (e.g. "S2_turn_jump orientation_mode:=full" -> <name>_S2_turn_jump_full_<seed>), so it
# does not collide with the first entry; the first entry keeps the plain name.
set -u
NAME=$1; LIST=$2; OUT=$3; shift 3
HERE="$(cd "$(dirname "$0")" && pwd)"
LAUNCH=${LAUNCH:-handover_demo.launch.py}
SEEDS=${SEEDS:-1 2}
MAX_LOAD=${MAX_LOAD:-5}
mkdir -p "$OUT/runs" "$OUT/logs"

declare -A SEEN
while read -r SCEN EXTRA; do
  [ -z "$SCEN" ] && continue
  case $SCEN in \#*) continue;; esac
  RUN=$SCEN
  if [ -n "${SEEN[$SCEN]:-}" ]; then
    for ARG in $EXTRA; do RUN=${RUN}_${ARG#*:=}; done
  fi
  SEEN[$SCEN]=1
  for SEED in $SEEDS; do
    TAG=${NAME}_${RUN}_${SEED}
    [ -f "$OUT/runs/$TAG.npz" ] && continue
    for _ in $(seq 1 60); do
      awk -v l="$(cut -d' ' -f1 /proc/loadavg)" -v m="$MAX_LOAD" 'BEGIN { exit !(l < m) }' && break
      sleep 5
    done
    LOG=$OUT/logs/$TAG.log
    # Own process group, so stopping it stops every node of this run and nothing else.
    # shellcheck disable=SC2086
    setsid ros2 launch fer_handover_demo "$LAUNCH" bringup:=light scenario:="$SCEN" \
      seed:="$SEED" log_level:=info end_on_release:=false $EXTRA "$@" > "$LOG" 2>&1 &
    PGID=$!
    # The probe starts with the launch, so it is connected before the scenario starts.
    python3 "$HERE/probe.py" "$OUT/runs/$TAG.npz" > "$OUT/logs/$TAG.probe" 2>&1
    for _ in $(seq 1 30); do
      command grep -q "handover_demo.*: done" "$LOG" && break
      sleep 1
    done
    echo "$TAG: $(tail -1 "$OUT/logs/$TAG.probe")"
    kill -INT -- -"$PGID" 2>/dev/null; sleep 8
    kill -KILL -- -"$PGID" 2>/dev/null; sleep 2
    # Fast DDS leaves its shared-memory files behind when a run is killed; in a container
    # used only for the campaign, CLEAN_SHM=1 removes them (a full /dev/shm breaks later runs)
    [ "${CLEAN_SHM:-0}" = 1 ] && rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
  done
done < "$LIST"
echo "campaign $NAME finished"
