#!/bin/bash
# Fly one building with all sensors on (visible simulator) and record the sensors to a ROS 2 bag for localization tests.
# Usage: ./record_flight.sh val_04      Result: bags/val_04/ and bags/val_04_flight.json
set -e; n=$1; D=$(cd "$(dirname "$0")" && pwd); P1=$D/../phase1; B=$D/../building
source /opt/ros/humble/setup.bash; mkdir -p $D/bags; rm -rf $D/bags/$n
$P1/stop.sh; rm -f $P1/logs/sim.log
setsid $P1/start.sh x500 --sensors --building $B/worlds/$n.json > /dev/null 2>&1 < /dev/null &
until grep -q DRONE_READY $P1/logs/sim.log 2>/dev/null; do sleep 2; done; sleep 15
ros2 bag record -o $D/bags/$n /lidar/points /imu/data /rangefinder/range /ground_truth/odom /clock /tf_static > $D/bags/${n}_record.log 2>&1 &
R=$!; sleep 5
python3 -W ignore $B/fly_building.py $B/worlds/$n.json --out $D/bags/${n}_flight.json || true
sleep 3; kill -INT $R; wait $R || true; $P1/stop.sh
ros2 bag info $D/bags/$n | head -20
