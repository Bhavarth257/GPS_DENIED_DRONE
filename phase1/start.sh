#!/bin/bash
# Open Isaac Sim with the drone, plus QGroundControl. Usage: ./start.sh [x500|iris] [--sensors] [--world room]   Close the Isaac window (or press Ctrl+C here) to stop.
cd "$(dirname "$0")"; SIM=~/indoor_drone/sim
ROS="env -u PYTHONPATH -u AMENT_PREFIX_PATH PYTHONNOUSERSITE=1 ROS_DISTRO=humble RMW_IMPLEMENTATION=rmw_fastrtps_cpp LD_LIBRARY_PATH=$HOME/indoor_drone/sim/isaac-sim-5.1.0/exts/isaacsim.ros2.bridge/humble/lib"
# Check this first: the next line stops our PX4, which would break a simulator that is already flying (issues_faced.md #30).
pgrep -f 'kit/python/bin/python3 run_drone.py' >/dev/null && { echo "The simulator is already running. Use that one, or run ./stop.sh first."; exit 1; }
./stop_px4.sh; trap ./stop_px4.sh EXIT
pgrep -x px4 >/dev/null && { echo "Another PX4 is already running; close it first."; exit 1; }
pgrep -x QGroundControl >/dev/null || $SIM/qgc/QGroundControl-5.0.8.AppImage > logs/qgc.log 2>&1 &
echo "Starting Isaac Sim; the first time can take a few minutes..."
$ROS systemd-run --user --scope -q -p MemoryMax=12G $SIM/isaac-sim-5.1.0/python.sh run_drone.py --model "${1:-x500}" --follow "${@:2}" > logs/sim.log 2>&1
echo "Simulator closed."
