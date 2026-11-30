#!/bin/bash
# stop this task's stack: its own odometry process (by pid file, outside stop.sh's patterns), then everything stop.sh matches in this domain
HERE=$(cd "$(dirname "$0")" && pwd); P="$HERE/logs/9.01/odom.pid"
[ -f "$P" ] && kill "$(cat "$P")" 2>/dev/null; rm -f "$P"
bash "$HERE/../../scripts/stop.sh"
