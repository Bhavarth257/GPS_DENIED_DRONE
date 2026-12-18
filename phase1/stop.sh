#!/bin/bash
# Stop the simulator started by start.sh, then its PX4. Nothing else is touched.
for p in $(pgrep -x python3); do tr '\0' ' ' < /proc/$p/cmdline | grep -q 'isaac-sim-5.1.0/kit/python/bin/python3 run_drone' && kill $p; done
for i in $(seq 30); do n=0; for p in $(pgrep -x python3); do tr '\0' ' ' < /proc/$p/cmdline | grep -q 'kit/python/bin/python3 run_drone' && n=1; done; [ $n = 0 ] && break; sleep 1; done; sleep 2; ~/indoor_drone/phase1/stop_px4.sh
