# Command reference

Every script in the project, grouped by what it does. For an overview and the results, see the [main README](../README.md).

- Commands are run from the folder named in each section.
- ROS 2 must be loaded first in every terminal: `source /opt/ros/humble/setup.bash`. The FAST-LIO2 programs and the command center also need `source ../ws/install/setup.bash`.
- Only one simulator can run at a time. The command center starts its own, so do not run `start.sh` next to it.

## Contents

- [Command center](#command-center)
- [Simulator and sensors](#simulator-and-sensors-phase1)
- [Buildings and radio](#buildings-and-radio-building)
- [Position: localization and drift](#position-localization-and-drift-phase3)
- [Flying without GPS](#flying-without-gps-phase3)
- [Mapping, safety and exploration](#mapping-safety-and-exploration-phase3)
- [Finding people](#finding-people-phase3)
- [Demonstrations and VLA training](#demonstrations-and-vla-training-phase4)

## Command center

| I want to... | Command (run inside `phase3/`) |
|---|---|
| **command center** (GCS v1) in the browser: start/stop the whole stack, live camera with YOLO boxes, live map of every floor, people found, radio link, mission log; buttons for take off, land and searching a floor; typed commands (type `help` for the list), keyboard control after typing `teleop` | `python3 gcs/server.py`, open http://localhost:8080 (ROS and `../ws/install/setup.bash` sourced first) |
| the drone's onboard commander alone (mission manager: take off, hold, turn left / turn right 45 / rotate 360, teleop, search, explore, go home, land; started by the command center) | `python3 commander.py ../building/worlds/val_04.json`; commands as JSON text on `/drone/command` |

## Simulator and sensors (`phase1/`)

| I want to... | Command (run inside `phase1/`) |
|---|---|
| open the simulator with the drone | `./start.sh x500` |
| ...with all sensors, in the two-floor test building | `./start.sh x500 --sensors --building ../building/worlds/phase1_test.json` |
| stop it | close the window, or `./stop.sh` |
| run the Phase 1 exit check (simulator open as in row 2) | `source /opt/ros/humble/setup.bash; python3 check_exit.py` |
| check the sensors while the drone stands in the small test room | `./start.sh x500 --sensors --world room`, then `python3 check_sensors.py` |

## Buildings and radio (`building/`)

| I want to... | Command (run inside `building/`) |
|---|---|
| see the floor plans | open `worlds/train_00.png` and so on; list with numbers: `worlds/index.csv` |
| fly any building | `../phase1/start.sh x500 --building $PWD/worlds/train_02.json`, then `python3 fly_building.py worlds/train_02.json` |
| make all 55 buildings again (same result every time) | `python3 generate.py` |
| repeat the ten-building exit check (about 3.5 hours) | `python3 fly_ten.py --again` |
| see where the radio works | `python3 comms.py worlds/train_02.json map.png` |
| run the radio link | `source /opt/ros/humble/setup.bash; python3 link_model.py worlds/train_02.json` |

Files: `layout.py` decides the rooms, furniture and people and checks the rules. `make_usd.py` turns that into a 3D scene. `route.py` plans a flight through every door.
`comms.yaml` holds every radio number, `dataset.yaml` the 40/5/10 split. **Do not change `dataset.yaml` or `layout.py` once training has started.**

`worlds/phase1_test.json` is the tested hand-made building. Keep the file: newer versions of `layout.py` would place its people differently.

## Position: localization and drift (`phase3/`)

FAST-LIO2 (LiDAR + motion sensor) is built in `ws/`. It is tested on recorded flights, so one flight can be replayed many times.

| I want to... | Command (run inside `phase3/`) |
|---|---|
| record a five-floor flight with all sensors (visible, about 25 min) | `./record_flight.sh val_04` |
| run FAST-LIO2 on it and score it against the true position | `./run_lio.sh val_04 2.0` (2 = twice real speed) |
| correct the height with the floor manager and score again | `python3 floor_manager.py val_04 runs/val_04_lio.csv; python3 eval_lio.py val_04 runs/val_04_fm_lio.csv` |
| the same live, with loop closure, while the drone flies (FAST-LIO2 must be running; `--no-loops` turns loop closure off) | `python3 floor_manager_node.py`; watch with `rviz2 -d live.rviz --ros-args -p use_sim_time:=true` |
| test that live program on a recorded flight, in about a minute | `python3 replay_node.py val_00` (`--slip 0.5` adds a sideways slip, `--turn 1.5` a heading drift) |
| try other FAST-LIO2 settings on all five recordings, old against new (about 35 min) | `./try_lio_settings.sh fastlio_imu_true.yaml imu`; table in `runs/compare_imu.txt` |
| score with a picture | `python3 eval_lio.py val_04 runs/val_04_lio.csv runs/val_04.png` |

Settings: `fastlio_x500.yaml`. `ws/src/livox_ros_driver2` holds only two message types FAST-LIO2 needs to compile.

## Flying without GPS (`phase3/`)

| I want to... | Command (run inside `phase3/`) |
|---|---|
| let the drone fly on its own position (no GPS, no compass) | start the simulator with `--own-position`, then FAST-LIO2, `floor_manager_node.py` and `python3 to_px4.py ../building/worlds/val_04.json`; fly with `python3 fly_building.py worlds/val_04.json --own` in `building/` |
| check the door finder on a recorded flight (seconds) | `python3 door_finder.py val_00 --error 0.30 --yaw-error 2` |
| fly through every door's middle, found with the LiDAR | add `--centre` to `fly_building.py ... --own` |

## Mapping, safety and exploration (`phase3/`)

| I want to... | Command (run inside `phase3/`) |
|---|---|
| build the 3D map from a recorded flight and check it against the real building (a minute) | `python3 mapper.py val_04`; picture `runs/val_04_map.png` |
| the map live while the drone flies (needs floor_manager_node.py) | `python3 mapper_node.py`; RViz shows the map and the frontiers |
| check the safety filter with a bad simulated pilot (seconds) | `python3 safety_filter.py val_04` |
| explore one floor with a simulated drone and LiDAR (a minute) | `python3 explore.py val_04 --floor 1`; picture `runs/val_04_explore_1.png` |
| explore floor 0 live by itself: map, explorer, safety filter, PX4 (own-position stack running, as above) | `python3 explore_fly.py ../building/worlds/val_04.json --minutes 6` |

## Finding people (`phase3/`)

| I want to... | Command (run inside `phase3/`) |
|---|---|
| find people with the camera while the drone flies (YOLO + depth; needs floor_manager_node.py) | `python3 person_node.py ../building/worlds/val_04.json --out runs/person/val_04.json`; RViz shows the boxes and the people found |
| re-place every sighting from the saved depth in each box with another locate rule, then score (no flying) | `python3 score_people.py runs/person/val_00_gcs.json --relocate upright` (rules: old, top, upright, biggest) |
| search the building: turn once on look spots in every room so the camera sees it all | add `--search 10` to `fly_building.py ... --own --centre` (10 = simulated seconds per turn) |
| score the people found against where they really are (gate: median error under 0.5 m) | `python3 score_people.py runs/person/val_04.json` (`--retrack` tries tracker settings on the saved sightings) |

## Demonstrations and VLA training (`phase4/`)

This part was tried and stopped (issue 61); the code is kept. The recordings and trained models are too large for the repository. Details and data format: [phase4/README.md](../phase4/README.md).

| I want to... | Command (run inside `phase4/`) |
|---|---|
| record expert demonstrations while the commander flies (camera, map, state, action, command text; one episode per command) | `python3 demo_recorder.py ../building/worlds/train_00.json` (see `phase4/README.md`) |
| collect demonstrations on many buildings through the command center | `python3 run_demos.py train_00 train_01 --floors 0 1`, or one chosen floor per building: `python3 run_demos.py train_00:2 train_01:3` |
| record all planned training flights, only while the charger is in and the USB disk has no errors; start it again after a restart, finished flights are skipped | `./record_all.sh` |
| turn the recordings into a LeRobot dataset (Python 3.12 environment with LeRobot) | `~/lerobot_env/bin/python to_lerobot.py` |
| train SmolVLA on Kaggle | import `kaggle_train_smolvla.ipynb` there; it is generated by `python3 make_kaggle_notebook.py kaggle_train_smolvla.ipynb` |
| run the trained VLA as a local service (needed by the next two; keep it open) | `~/lerobot_env/bin/python vla_server.py MODEL_FOLDER` |
| compare the VLA with the expert on recorded flights it was not trained on (no simulator) | `python3 check_vla.py demos/EPISODE_FOLDER` |
| let the VLA fly the searches: start the command center like this, then use it as always. Put `VLA_MARKS=0` in front for the pilot model of 2026-12-23, which was trained without map marks | `cd ../phase3 && COMMANDER=../phase4/vla_commander.py python3 gcs/server.py` |
| record expert flights in a validation building, to test the VLA on (never used for training) | `python3 run_demos.py val_00 --floors 0 1 --out demos_val` |
