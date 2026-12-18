#!/bin/bash
# Run FAST-LIO2 on a recorded flight and score it against the simulator's true position.
# Usage: ./run_lio.sh val_04 [rate] [settings.yaml] [tag]     Result: runs/<name>[_tag]_lio.csv and the score printed by eval_lio.py
# Set ROS_DOMAIN_ID to run several at once without them hearing each other.
D=$(cd "$(dirname "$0")" && pwd); n=$1; rate=${2:-1.0}; cfg=${3:-$D/fastlio_x500.yaml}; tag=${4:+_$4}
source /opt/ros/humble/setup.bash; source $D/../ws/install/setup.bash; mkdir -p $D/runs; out=$D/runs/${n}${tag}_lio.csv
$D/../ws/install/fast_lio/lib/fast_lio/fastlio_mapping --ros-args --params-file $cfg > $D/runs/${n}${tag}_fastlio.log 2>&1 & L=$!
python3 $D/lio_log.py $out & G=$!
sleep 3; ros2 bag play $D/bags/$n -r $rate --topics /lidar/points /imu/data > /dev/null 2>&1
sleep 3; kill -INT $G; kill -TERM $L; sleep 2; kill -KILL $L 2>/dev/null; wait $G 2>/dev/null   # FAST-LIO2 ignores Ctrl+C
python3 -W ignore $D/eval_lio.py $n $out $D/runs/${n}${tag}.png 2>&1 | grep -v "INFO\|UserWarning\|warnings.warn"
