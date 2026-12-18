#!/bin/bash
# FAST-LIO2 + floor manager on every recorded building given, two at a time, then one summary: runs/summary.txt
D=$(cd "$(dirname "$0")" && pwd); cd $D; source /opt/ros/humble/setup.bash
one() { ROS_DOMAIN_ID=$2 ./run_lio.sh $1 2.0 > runs/$1_raw.txt 2>&1; python3 -W ignore floor_manager.py $1 runs/$1_lio.csv > runs/$1_fm_floors.txt 2>&1; python3 -W ignore eval_lio.py $1 runs/$1_fm_lio.csv runs/$1_fm.png 2>&1 | grep -v "INFO\|UserWarn\|warnings.warn" > runs/$1_fm.txt; }
set -- "$@"; i=0
while [ $# -gt 0 ]; do one $1 21 & [ $# -gt 1 ] && one $2 22 & wait; shift; shift 2>/dev/null; done
for f in runs/*_fm.txt; do echo "=== $(basename $f _fm.txt): FAST-LIO2 alone"; grep -E "^ +[0-9]|PASS|FAIL" runs/$(basename $f _fm.txt)_raw.txt; echo "--- with floor manager"; cat $f; grep "floors found" runs/$(basename $f _fm.txt)_fm_floors.txt; done > runs/summary.txt
