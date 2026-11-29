#!/bin/bash
# The whole capstone in one command:  projects/p10_autonomous-patrol/run_patrol.sh NAME [MAP_YAML] [mission.py options]
#   fresh stack -> Nav2 + AMCL on MAP behind the p02 safety node -> bag + chase camera -> patrol -> stop recorders -> bag_metrics
# MAP_YAML defaults to project 7's map (ignored with DIRECT=1, which keeps up.sh's Nav2 on the arena map and no safety node). LAUNCH_ARGS="a_max:=[0.8,0.5,1.0]" is passed to capstone.launch.py. BAG=dir overrides where the bag goes (default bags/p10_NAME, about 10 MiB per sim second).
cd "$(dirname "$0")/../.." || exit 1; source ./env.sh
NAME=${1:?usage: run_patrol.sh NAME [MAP_YAML] [mission.py options]}; MAP=$(realpath "${2:-projects/p07_build-a-map/maps/arena_slam.yaml}")
shift; [ $# -gt 0 ] && shift
P=projects/p10_autonomous-patrol; BAG=${BAG:-bags/p10_$NAME}; LOG=$P/logs/$NAME; mkdir -p $P/logs $P/results
[ -e "$BAG" ] && { echo "$BAG exists; choose another NAME or BAG"; exit 1; }
[ -e "$P/results/$NAME.json" ] && { echo "$P/results/$NAME.json exists; choose another NAME"; exit 1; }

bash $P/stop_capstone.sh                        # a safety node left from an earlier run would double the /cmd_vel publishers
scripts/up.sh || exit 1                         # simulator, estimation, and a Nav2 that drives /cmd_vel directly...
[ -n "$DIRECT" ] && set -- "$@" --direct && MAP="up.sh default map"        # experiment only: keep up.sh's Nav2, which drives /cmd_vel with no safety node
[ -z "$DIRECT" ] && bash scripts/stop.sh nav    # ...which we replace with one whose output goes through the safety node
for try in 1 2 3; do
  [ -n "$DIRECT" ] && break
  (setsid ros2 launch $P/capstone.launch.py map:="$MAP" $LAUNCH_ARGS > "$LOG.nav.log" 2>&1 &)
  for i in $(seq 60); do
    [ "$(grep -c 'Managed nodes are active' "$LOG.nav.log")" -ge 2 ] && break; grep -q 'Aborting bringup' "$LOG.nav.log" && break; sleep 2
  done
  [ "$(grep -c 'Managed nodes are active' "$LOG.nav.log")" -ge 2 ] && ! grep -q 'Aborting bringup' "$LOG.nav.log" && break
  echo "nav2 bring-up failed (attempt $try), retrying"; bash scripts/stop.sh nav; [ "$try" = 3 ] && exit 1
done
echo "chain up on $(basename "$MAP")${DIRECT:+ (direct, no safety node)}"

# setsid: each recorder leads its own process group, so the kills below reach only these recorders
setsid scripts/record_bag.sh "$BAG" > "$LOG.bag.log" 2>&1 & REC=$!
setsid python3 $P/record.py "${BAG}_chase.mp4" --topic /chase/cam/image_raw --width 640 \
  > "$LOG.cam.log" 2>&1 & CAM=$!
sleep 6
python3 $P/mission.py "$NAME" "$@" 2>&1 | tee "$LOG.mission.log"; RC=${PIPESTATUS[0]}
sleep 4; kill -INT -- -"$REC"; kill -TERM -- -"$CAM"; wait "$REC" "$CAM"       # wait until the bag and the video are closed
[ "$RC" = 0 ] && python3 src/go2_nav_sim/scripts/bag_metrics.py "$BAG" --json "$P/results/${NAME}_bag.json" > /dev/null && echo "wrote $P/results/${NAME}_bag.json"
echo "bag $BAG, chase video ${BAG}_chase.mp4; the stack is still up (stop it with $P/stop_capstone.sh)"
exit "$RC"
