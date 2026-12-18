# Changes made inside third-party software

These folders are not in git (see `.gitignore`). After installing them, apply these:

| Software | Version | Change |
|---|---|---|
| PegasusSimulator | commit 644da37 (v5.1.0) | `git apply pegasus_configs.diff`: points Pegasus at our PX4 folder |
| PX4-Autopilot | v1.14.3 | copy `10050_isaac_x500` into `ROMFS/px4fmu_common/init.d-posix/airframes/` |
| FAST_LIO | hku-mars/FAST_LIO, branch ROS2, commit cc3c9e8 | none; clone into `ws/src/FAST_LIO` with `--recursive` |
