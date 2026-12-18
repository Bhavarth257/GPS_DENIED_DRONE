#!/bin/bash
# Run a Python script with Isaac Sim's own USD library, without starting the simulator. Usage: ./usdpy.sh script.py args
I=$HOME/indoor_drone/sim/isaac-sim-5.1.0; U=$(ls -d $I/extscache/omni.usd.libs-*)
exec env -u AMENT_PREFIX_PATH PYTHONNOUSERSITE=1 PYTHONPATH=$U:$HOME/indoor_drone/sim/isaac-sim-5.1.0/extscache/omni.kit.pip_archive-0.0.0+69cbf6ad.lx64.cp311/pip_prebundle LD_LIBRARY_PATH=$U/bin:$I/kit/python/lib $I/kit/python/bin/python3 "$@"
