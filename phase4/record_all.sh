#!/bin/bash
# Record all planned training flights, one after the other. Finished flights are skipped, so just start it again after a restart:
#   ./record_all.sh                    the plan below            ./record_all.sh train_20 train_21:3      other flights (see run_demos.py)
# It flies only while the charger is in, and stops for good when the disk has errors: this laptop runs from a USB disk that lost its
# connection on 2026-12-24 and froze everything (issue 58).
PLAN="train_18:1 train_19:0 train_19:1
train_00:2 train_01:3 train_02:4 train_03:2 train_04:3 train_05:4 train_06:2 train_07:3 train_08:4 train_09:2 train_10:3 train_11:4 train_12:2 train_13:3 train_14:4
train_15:2 train_16:3 train_17:4 train_18:2 train_19:3 train_00:3 train_02:2 train_04:4 train_06:3 train_08:2 train_10:4 train_12:3 train_14:2 train_16:4 train_18:4"
cd "$(dirname "$0")"; [ $# -gt 0 ] && PLAN="$*"
POWER=${POWER:-/sys/class/power_supply/A*/online}; RUN=${RUN:-python3 -u run_demos.py}; SETTLE=${SETTLE:-20}
if [ -z "$INHIBITED" ]; then INHIBITED=1 exec systemd-inhibit --what=sleep:idle --who="indoor drone" --why="demo recording" "$PWD/record_all.sh" "$@"; fi
source /opt/ros/humble/setup.bash; source ../ws/install/setup.bash; unset COMMANDER VLA_MARKS; mkdir -p demos
set -m                                                       # every program gets its own group and still listens to Ctrl+C
plugged() { cat $POWER | grep -q 1; }
disk_errors() { ${DISK_LOG:-journalctl -b _TRANSPORT=kernel --no-pager -q} 2>/dev/null | grep -cE "uas_eh|I/O error"; }
say() { echo "$(date +%H:%M:%S) $*"; }
halt() { [ -n "$pid" ] && kill -INT "$pid" 2>/dev/null && wait "$pid"; pid=; }
trap 'say "stopping"; halt; exit 1' INT TERM
had=$(disk_errors); n=0
while true; do
    plugged || say "waiting for the charger"
    until plugged; do sleep 2; done; sleep "$SETTLE"; plugged || continue
    if [ -z "$NO_SERVER" ] && ! ss -ltn | grep -q "127.0.0.1:8080 "; then (cd ../phase3 && exec nohup python3 gcs/server.py > ../phase4/demos/gcs.out 2>&1 < /dev/null) & sleep 5; fi
    say "recording"; $RUN $PLAN --seed 5 & pid=$!; out=
    while kill -0 "$pid" 2>/dev/null; do
        plugged || { say "the charger is out: closing the simulator, this flight is flown again later"; halt; out=1; break; }
        if [ $((++n % 20)) = 0 ] && [ "$(disk_errors)" -gt "$had" ]; then say "DISK ERRORS: stopping. Check the cable of the USB disk before going on"; halt; exit 2; fi
        sleep 1
    done
    [ -z "$out" ] && { wait "$pid"; say "ended (code $?)"; exit; }
done
