#!/bin/bash
# Stop only the PX4 that belongs to this project, and wait until it is gone. Any other PX4 on the machine is left alone.
mine() { for p in $(pgrep -x px4); do [ "$(readlink /proc/$p/exe)" = "$HOME/indoor_drone/sim/PX4-Autopilot-1.14.3/build/px4_sitl_default/bin/px4" ] && echo $p; done; }
for p in $(mine); do kill $p; done
for i in 1 2 3 4 5 6; do [ -z "$(mine)" ] && exit 0; sleep 0.5; done
for p in $(mine); do kill -9 $p; done; sleep 0.5
