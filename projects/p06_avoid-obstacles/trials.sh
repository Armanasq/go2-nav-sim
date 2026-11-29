#!/bin/bash
# Round trips A -> B -> A with avoid.launch.py, unattended.
# usage: bash projects/p06_avoid-obstacles/trials.sh FIRST LAST
#   runs legs my_abFIRST, my_baFIRST, ..., my_abLAST, my_baLAST and prints the start and RESULT line of each.
# A leg that does not end REACHED leaves the robot where it gave up. The same goal is then retried as NAME_retry1,
# NAME_retry2 (at most 3 times) so that the next leg starts on A or B again. The retries are walks back to the start:
# score only the legs without _retry. Run it with only sim.launch.py up.
cd "$(dirname "$0")/../.." || exit 1
LOG=$(mktemp)
trap 'rm -f "$LOG"' EXIT

leg() {  # NAME GX GY
  ros2 launch projects/p06_avoid-obstacles/avoid.launch.py gx:="$2" gy:="$3" name:="$1" 2>&1 |
    grep --line-buffered -E "start at|RESULT" | tee "$LOG"
  grep -q 'RESULT REACHED' "$LOG"
}

walk() {  # NAME GX GY: the leg, then up to 3 retries to the same goal
  echo "== $1"
  leg "$@" && return
  for k in 1 2 3; do
    echo "== $1_retry$k (back to the start, do not score)"
    leg "$1_retry$k" "$2" "$3" && return
  done
  echo "== $1: no retry reached the goal; stop here and walk the robot back by hand" >&2
  exit 1
}

for i in $(seq "${1:?FIRST}" "${2:?LAST}"); do
  walk "my_ab$i" 4.0 3.0
  walk "my_ba$i" -4.5 -3.5
done
