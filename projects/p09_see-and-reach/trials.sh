#!/bin/bash
# Walk to each start pose with Nav2, turn to the start heading, take a snapshot, run see_and_reach.py, take another snapshot.
# usage: bash projects/p09_see-and-reach/trials.sh [NAME ...]      (default: all five starts)
# Needs scripts/up.sh running. Everything goes to $P09_DIR (default ~/p09): NAME.csv, NAME_start.npz, NAME_end.npz, and the
# RESULT lines appended to trials.txt. The author's files in results/ are never written.
cd "$(dirname "$0")/../.." || exit 1
P=projects/p09_see-and-reach
D=${P09_DIR:-$HOME/p09}
declare -A START=(            # world x, y (m), yaw (rad)
  [s1]="4.0 -1.0 1.5708"      # B 4 m straight ahead
  [s2]="2.0 -1.0 0.0"         # B 63 deg to the left, outside the 69 deg field of view
  [s3]="-1.0 1.0 3.1416"      # facing away from B, 5.4 m
  [s4]="1.0 2.5 -1.5708"      # facing south, B 100 deg to the left
  [s5]="4.8 0.0 3.1416")      # facing west, B 75 deg to the right: the left-turning search goes the long way round
mkdir -p "$D"
# Nav2 only has to bring the robot to the start position; face.py sets the heading on ground truth. With the stack's yaw
# tolerance of 0.3 rad, Regulated Pure Pursuit dithered between the path and the goal heading 0.3 m from the goal and one
# walk from B to s5 ended RESULT FAILED after 338 s; with pi the same walk SUCCEEDED in 39 s (README step 7, project 8)
ros2 param set /controller_server general_goal_checker.yaw_goal_tolerance 3.14 >/dev/null || echo "could not set the yaw tolerance"
for name in ${*:-s2 s1 s5 s4 s3}; do        # every walk after the first starts next to B, where the last run stopped
  echo "== $name: walk to ${START[$name]}"
  for try in 1 2 3; do                      # Nav2 often gives up short of the pose; two more tries, then start from there
    r=$(python3 src/go2_nav_sim/scripts/go_to_goal.py ${START[$name]} 2>&1 | grep RESULT); echo "$r"
    [[ $r == *SUCCEEDED* ]] && break
  done
  python3 $P/face.py ${START[$name]##* }    # a walk that stops short leaves Nav2's heading; turn to the start heading
  python3 $P/snapshot.py "$D/${name}_start.npz"
  python3 $P/detect.py "$D/${name}_start.npz"
  # Nav2 can fail without leaving the marker (it did once from the end of s5). Closer than 1.5 m the marker can be cut
  # off by the image side and read short, so the run would mean nothing: skip it and say so. B = (4.0, 3.0), make_arena.py
  if ! python3 -c "import math, sys, numpy as np; x, y, _ = np.load(sys.argv[1])['pose']; sys.exit(math.hypot(x - 4.0, y - 3.0) < 1.5)" "$D/${name}_start.npz"; then
    r="SKIP $name: Nav2 left the robot within 1.5 m of B; run 'trials.sh $name' again"; echo "$r"; echo "$r" >> "$D/trials.txt"; continue
  fi
  r=$(python3 $P/see_and_reach.py --name "$name" --dir "$D" 2>&1 | grep RESULT); echo "$r"; echo "$r" >> "$D/trials.txt"
  python3 $P/snapshot.py "$D/${name}_end.npz"
done
