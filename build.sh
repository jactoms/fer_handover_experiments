#!/bin/bash
# Capped colcon build of the experiments workspace (run in ros2_ws, with the fer_ros2 workspace
# sourced). Checks the load first: uncapped C++ builds have run the laptop out of memory.
set -e
load=$(cut -d' ' -f1 /proc/loadavg)
avail=$(awk '/MemAvailable/ {print int($2 / 1024)}' /proc/meminfo)
echo "load ${load}, ${avail} MB available"
if awk "BEGIN {exit !(${load} > 6 || ${avail} < 3000)}"; then
  echo "The machine is busy; wait, or close other programs, and run again." >&2
  exit 1
fi
MAKEFLAGS=-j3 colcon build --parallel-workers 1 --symlink-install --merge-install "$@"
