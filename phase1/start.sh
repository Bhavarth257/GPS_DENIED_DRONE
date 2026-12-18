#!/bin/bash
# Open Isaac Sim with the drone, plus QGroundControl. Usage: ./start.sh [x500|iris] [--sensors] [--world room]   Close the Isaac window (or press Ctrl+C here) to stop.
cd "$(dirname "$0")"; SIM=~/indoor_drone/sim
ROS="env -u PYTHONPATH -u AMENT_PREFIX_PATH PYTHONNOUSERSITE=1 ROS_DISTRO=humble RMW_IMPLEMENTATION=rmw_fastrtps_cpp LD_LIBRARY_PATH=$HOME/indoor_drone/sim/isaac-sim-5.1.0/exts/isaacsim.ros2.bridge/humble/lib"
./stop_px4.sh; trap ./stop_px4.sh EXIT
pgrep -x px4 >/dev/null && { echo "Another PX4 is already running; close it first."; exit 1; }
pgrep -x QGroundControl >/dev/null || $SIM/qgc/QGroundControl-5.0.8.AppImage > logs/qgc.log 2>&1 &
echo "Starting Isaac Sim; the first time can take a few minutes..."
$ROS systemd-run --user --scope -q -p MemoryMax=12G $SIM/isaac-sim-5.1.0/python.sh run_drone.py --model "${1:-x500}" --follow "${@:2}" > logs/sim.log 2>&1
echo "Simulator closed."
