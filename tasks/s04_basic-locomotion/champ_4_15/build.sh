#!/bin/bash
# Build CHAMP with the speed-scheduled gait (task 4.15) into /tmp/fix_73/install; the repo workspace is untouched.
# Use: source /tmp/fix_73/install/setup.bash after env.sh so these champ packages shadow the upstream ones.
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
UP="$HERE/../../../src/third_party/unitree-go2-ros2/champ"
W=/tmp/fix_73/ws
rm -rf $W/src; mkdir -p $W/src
cp -r "$UP/champ" "$UP/champ_base" $W/src/
cp "$HERE/phase_generator.h" "$HERE/leg_controller.h" $W/src/champ/include/champ/leg_controller/
cd $W && colcon build --packages-select champ champ_base --build-base /tmp/fix_73/build --install-base /tmp/fix_73/install 2>&1 | tail -5
