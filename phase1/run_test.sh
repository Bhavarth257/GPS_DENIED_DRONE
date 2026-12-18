#!/bin/bash
# Automatic test: open the simulator window, fly the waypoint square, stop everything. Usage: run_test.sh [run_drone.py options]
cd "$(dirname "$0")"; ISAAC=~/indoor_drone/sim/isaac-sim-5.1.0
ROS="env -u PYTHONPATH -u AMENT_PREFIX_PATH PYTHONNOUSERSITE=1 ROS_DISTRO=humble RMW_IMPLEMENTATION=rmw_fastrtps_cpp LD_LIBRARY_PATH=$HOME/indoor_drone/sim/isaac-sim-5.1.0/exts/isaacsim.ros2.bridge/humble/lib"
./stop_px4.sh; trap ./stop_px4.sh EXIT
pgrep -x px4 >/dev/null && { echo "Another PX4 is already running; close it first."; exit 1; }
rm -f logs/truth.csv
$ROS timeout -k 15 560 systemd-run --user --scope -q -p MemoryMax=12G $ISAAC/python.sh run_drone.py --follow --seconds 500 "$@" > logs/sim.log 2>&1 &
SIM=$!
for i in $(seq 240); do grep -aq DRONE_READY logs/sim.log && break; kill -0 $SIM 2>/dev/null || { echo "SIM DIED"; exit 1; }; sleep 1; done
grep -aq DRONE_READY logs/sim.log || { echo "SIM NOT READY after 240s"; kill $SIM; exit 1; }
echo "sim ready after ${i}s"
timeout 280 python3 fly_waypoints.py | tee logs/fly.log; R=${PIPESTATUS[0]}
nvidia-smi --query-gpu=memory.used,utilization.gpu --format=csv,noheader; free -m | awk 'NR==2{print "RAM used MB",$3}'
kill $SIM; wait $SIM 2>/dev/null; sleep 3; exit $R
