#!/usr/bin/env bash
set -o pipefail
cd "$(dirname "$0")/.." || exit 1
BAG=${1:?usage: run_mission.sh <bag_dir>}
if [[ -e "$BAG" || -L "$BAG" ]]; then
    printf 'Bag destination already exists: %s\n' "$BAG" >&2
    exit 1
fi
source ./env.sh || exit 1
command -v ros2 >/dev/null || { echo "ROS 2 environment is unavailable" >&2; exit 1; }
mkdir -p logs || exit 1
scripts/up.sh || exit 1
REC=

stop_recording() {
    if [[ -n "$REC" ]]; then
        kill -INT -- "-$REC" 2>/dev/null || kill -INT "$REC" 2>/dev/null || true
        wait "$REC" 2>/dev/null || true
        REC=
    fi
}

trap stop_recording EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid scripts/record_bag.sh "$BAG" > logs/bag.log 2>&1 &
REC=$!
sleep 6
if ! kill -0 "$REC" 2>/dev/null; then
    echo "Bag recorder exited before mission start; see logs/bag.log" >&2
    exit 1
fi

python3 src/go2_nav_sim/scripts/go_to_goal.py | tee logs/mission.log
statuses=("${PIPESTATUS[@]}")
sleep 4
stop_recording
if (( statuses[0] != 0 )); then
    exit "${statuses[0]}"
fi
if (( statuses[1] != 0 )); then
    echo "Mission log could not be written" >&2
    exit "${statuses[1]}"
fi
if [[ ! -s "$BAG/metadata.yaml" ]]; then
    echo "Mission ended without a finalized bag; see logs/bag.log" >&2
    exit 1
fi
