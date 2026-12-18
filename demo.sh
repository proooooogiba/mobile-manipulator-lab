#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
source install/local_setup.bash
mkdir -p run
setsid ./start.sh "$@" >run/launch.log 2>&1 &
lab=$!
stop_lab() {
    kill -INT -- "-$lab" 2>/dev/null || true
    wait "$lab" 2>/dev/null || true
}
trap stop_lab EXIT
ros2 run mobile_manipulator arm_demo --sitl "$PWD/sitl-start.sh" --ros-args -p use_sim_time:=true
python3 tools/check_run.py
