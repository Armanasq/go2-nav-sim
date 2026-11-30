#!/bin/bash
# Start the stage-9 stack on one of the worlds in worlds/, the way scripts/up.sh does (stop, sim, estimation, each after the
# previous one is ready), then one of two back ends:
#   up.sh map <world>             slam_toolbox in mapping mode, owning the map frame (the overrides of p07 map.launch.py)
#   up.sh loc <world> <map.yaml>  map_server + AMCL (nav2_bringup localization_launch.py, params/amcl.yaml); no Nav2
# ODOM=gt up.sh ...  odometry from simulator ground truth (sim.launch.py odom:=gt) and only the 2D scan of estimation.launch.py,
# to separate a mapping failure from an odometry failure. SLAM_ARGS="-p name:=value ..." adds slam_toolbox parameters.
HERE=$(cd "$(dirname "$0")" && pwd); MODE=${1:?usage: up.sh map|loc <world> [<map.yaml>]}; W=${2:?world}
MAP=$( [ -n "$3" ] && realpath "$3" )
cd "$HERE/../.."; source ./env.sh
L=${FIXLOGS:-$HERE/logs}; mkdir -p "$L"
GZPORT=${GAZEBO_MASTER_URI##*:}
bash scripts/stop.sh; for i in $(seq 20); do ss -ltn 2>/dev/null | grep -q ":$GZPORT " || break; sleep 1; done
wait_for() { for i in $(seq "$2"); do eval "$1" >/dev/null 2>&1 && return 0; sleep 2; done; echo "TIMEOUT waiting for: $3"; return 1; }

(setsid ros2 launch go2_nav_sim sim.launch.py world:="$HERE/worlds/$W.world" odom:="${ODOM:-lidar}" > "$L/sim.log" 2>&1 &)
wait_for 'timeout 5 gz stats -d 1 | grep -q Factor' 75 "gazebo" || exit 1
wait_for 'timeout 10 ros2 topic echo --once /imu/data --no-daemon' 40 "robot sensors (/imu/data)" || exit 1
if [ "${ODOM:-lidar}" = gt ]; then
  (setsid ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node --ros-args --params-file "$PWD/src/go2_nav_sim/config/scan.yaml" \
     -r cloud_in:=/lidar/points -r scan:=/scan -p use_sim_time:=true > "$L/est.log" 2>&1 &)
  wait_for 'timeout 10 ros2 topic echo --once /scan --no-daemon --field header' 30 "/scan" || exit 1
else
  (setsid ros2 launch go2_nav_sim estimation.launch.py > "$L/est.log" 2>&1 &)
  wait_for 'grep -q " pose=" "$L/est.log"' 30 "lidar odometry" || exit 1
fi

if [ "$MODE" = map ]; then
  (setsid ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file "$PWD/src/go2_nav_sim/config/slam.yaml" \
     -p map_frame:=map -p transform_publish_period:=0.05 -p use_sim_time:=true $SLAM_ARGS > "$L/slam.log" 2>&1 &)
  wait_for 'timeout 10 ros2 topic echo --once /map --no-daemon --field info.resolution' 30 "slam_toolbox /map" || exit 1
else
  (setsid ros2 launch nav2_bringup localization_launch.py map:="$MAP" params_file:="${AMCL_PARAMS:-$HERE/params/amcl.yaml}" \
     use_sim_time:=true autostart:=true > "$L/loc.log" 2>&1 &)
  wait_for 'grep -q "Managed nodes are active" "$L/loc.log"' 45 "map_server + amcl" || exit 1
fi
echo "stack up: $MODE $W"
