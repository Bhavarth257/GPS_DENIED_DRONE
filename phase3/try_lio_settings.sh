#!/bin/bash
# Try other FAST-LIO2 settings on all five recorded flights and compare them with today's settings (fastlio_x500.yaml, results in runs/val_0N_lio.csv).
# Usage: ./try_lio_settings.sh fastlio_imu_true.yaml imu        about 35 minutes; no simulator needed
#   1. FAST-LIO2 with the new settings on each recording (played at double speed, three at a time)  -> runs/val_0N_imu_lio.csv
#   2. both FAST-LIO2 runs fed through our full chain (hover hold, floor manager, loop closure) by replay_node.py
#   3. one table, old against new: runs/compare_imu.txt
D=$(cd "$(dirname "$0")" && pwd); cd $D; cfg=$(realpath "$1"); tag=$2
[ -f "$cfg" ] && [ -n "$tag" ] || { echo "usage: ./try_lio_settings.sh SETTINGS.yaml TAG"; exit 1; }
pgrep -f fastlio_mapping > /dev/null && { echo "FAST-LIO2 is already running somewhere; close it first so the runs don't slow each other down."; exit 1; }
source /opt/ros/humble/setup.bash; source ../ws/install/setup.bash; export cfg tag
names="val_00 val_03 val_02 val_01 val_04"                                  # longest recording first, so the three slots finish close together
lio() { ROS_DOMAIN_ID=$((40 + ${1: -1})) ./run_lio.sh $1 2.0 $cfg $tag > runs/$1_${tag}_raw.txt 2>&1; echo "    $1 done ($(date +%H:%M))"; }
replay() { ROS_DOMAIN_ID=$((50 + ${1: -1})) python3 -W ignore replay_node.py $1 $2 > runs/$1_replay$3.txt 2>&1; }
export -f lio replay

echo "1/3  FAST-LIO2 with $(basename $cfg) on five recordings, three at a time (started $(date +%H:%M), about 30 min)"
printf "%s\n" $names | xargs -P 3 -I{} bash -c 'lio {}'
echo "2/3  old and new FAST-LIO2 runs through the full chain (a few minutes)"
for n in $names; do python3 -W ignore eval_lio.py $n runs/${n}_lio.csv > /dev/null 2>&1; done   # re-score the old runs so they also save sideways/height/gap
printf "%s\n" $names | xargs -P 3 -I{} bash -c 'replay {} "" ""; replay {} "--tag $tag" _$tag'
echo "3/3  table"
python3 compare_lio.py $tag $names | tee runs/compare_$tag.txt
