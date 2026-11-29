#!/bin/bash
# Stop the capstone and the stack:  projects/p10_autonomous-patrol/stop_capstone.sh
# scripts/stop.sh stops the Nav2 nodes but not capstone.launch.py itself or the safety node it started (neither matches its
# patterns), and a safety node left over doubles the /cmd_vel publishers of the next run. Same rule as stop.sh: only processes
# whose environment has this shell's ROS_DOMAIN_ID (default 42).
cd "$(dirname "$0")/../.." || exit 1
DOM=${ROS_DOMAIN_ID:-42}; PAT='capstone\.launch\.py|p02_teleop-and-safety/safety_node\.py|p10_autonomous-patrol/(mission|delay_node)\.py'
targets() {
  for d in /proc/[0-9]*; do
    [ "${d#/proc/}" = $$ ] && continue; [ -r "$d/environ" ] || continue
    tr '\0' '\n' < "$d/environ" 2>/dev/null | grep -qx "ROS_DOMAIN_ID=$DOM" || continue
    tr '\0' ' ' < "$d/cmdline" 2>/dev/null | grep -qE "$PAT" && echo "${d#/proc/}"
  done
}
t=$(targets); [ -n "$t" ] && kill -INT $t 2>/dev/null && sleep 2
t=$(targets); [ -n "$t" ] && kill -KILL $t 2>/dev/null
bash scripts/stop.sh "$@"
