# Indoor Search Drone

**A simulated drone that flies through a five-floor building without GPS, finds people, and reports where they are.**

You type "search floor 2". The drone takes off, climbs the stairs, looks into every room, marks the people it finds on a live map, and flies back before its battery runs out.

![People found by the drone](docs/images/people_found.jpg)

*People found by the drone's camera during searches. The numbers show the detector's confidence and the distance to the person.*

## Overview

Searching a building with a drone is hard. GPS does not work indoors, radio signals fade behind walls, and a drone 0.61 m wide has to pass through doors 0.9 m wide.

This project builds such a drone in simulation, in two stages:

1. **A classical system** of separate, testable parts for position, mapping, safety and person detection. This works today.
2. **A vision-language-action (VLA) model** that learns to fly the same searches from camera pictures and plain-language commands. The classical system acts as its teacher. This stage is in progress.

Everything runs on one laptop with a 4 GB graphics card. Only the VLA training runs in the cloud.

## Results so far

All results come from simulation. The simulator's true position is used only to measure errors, except where noted.

### Finding people

Searches of three validation buildings, which are kept apart from the training buildings. The target is a median error under 0.5 m.

| Building | People found | Median position error | False reports |
|---|---|---|---|
| val_00 (corridors) | 6 of 8 | 0.26 m | 1 |
| val_01 (open plan) | 8 of 9 | 0.17 m | 3 |
| val_04 (open plan) | 2 of 3 | 0.13 m | 0 |
| **Total** | **16 of 20** | **0.18 m** | **4** |

All four missed people were partly hidden behind furniture. The val_00 and val_01 rows each combine two flights, because one battery does not cover a whole building.

### Flying and positioning

| What was tested | Result |
|---|---|
| Flying without GPS or compass, two buildings, with door centring | 83 of 83 doors passed, no contact |
| Sideways position error, worst moment of a flight | 0.16 m and 0.20 m in the latest searches of two validation buildings, 0.31 m in a training building and 0.39 m in a test building (target 0.3 m) |
| Safety filter against a deliberately bad pilot, simplified simulation | 0 of 200 wall crashes with the filter, 200 of 200 without |
| Exploring one floor, given only the building's outline | 94% of the floor seen in 156 simulated seconds, no contact |
| Generated buildings, checked by flying through ten of them | 424 of 424 doors passed (this test used the true position) |

![Exploring an unknown floor](docs/images/exploration.png)

*A separate test in a simplified simulation: exploring another floor of the same building without a plan. The blue line is the drone's path.*

## How it works

```mermaid
flowchart LR
    subgraph Drone
        S[LiDAR, motion sensor,<br/>camera, rangefinder] --> P[Position<br/>FAST-LIO2 + drift correction]
        P --> M[Map of each floor]
        S --> D[Person finder<br/>YOLO + depth]
        P --> D
        P --> C[Commander]
        M --> C
        C --> F[Safety filter]
        F --> X[PX4 autopilot]
        C -->|planned room search| X
    end
    O[Operator<br/>command center] <-->|simulated radio link| C
    D -->|people found| O
```

| Part | What it does |
|---|---|
| **Position** | FAST-LIO2 estimates movement from the LiDAR and motion sensor. Three corrections remove its drift: floor height, recognising places seen before, and wall directions. |
| **Door centring** | Finds the middle of each doorway in the LiDAR scan and lines the drone up before it goes through. |
| **Map** | Builds a 3D map of each floor in 10 cm cells while flying. |
| **Person finder** | YOLO finds people in the camera picture, and the depth image gives their position. Repeated sightings are merged. |
| **Commander** | Turns text commands into flights: search, explore, go home, resume, land. It flies home while there is still enough battery for the way back. |
| **Safety filter** | Slows the drone near obstacles during exploring, manual control and level flight home. The room search follows a planned route with tested clearance instead. |
| **Radio model** | Weakens the link with distance and walls. The drone keeps working when the connection drops. |

### Command center

The operator works from a web page with the live map, camera, people found, drone status and mission log. The drone takes buttons, typed commands or keyboard control.

![Command center during a live search](docs/images/command_center.png)

*A live search at a moment when the radio link is lost. The page shows how old its information is, and the drone carries on by itself.*

### Test buildings

A generator creates 55 different five-floor buildings with rooms, furniture, stairs, dark rooms and 356 people who stand, sit, crouch or lie down. They are split into 40 for training, 5 for validation and 10 for the final test. Two of the test buildings have a ring-shaped layout that appears nowhere else.

![Floor plans of one generated building](docs/images/floor_plans.png)

*Four of the five floors of one training building. Coloured dots are people; the green triangle is the start.*

## Project status

| Phase | Goal | Status |
|---|---|---|
| 1 | Drone and sensors in the simulator | Done |
| 2 | Building generator and radio model | Done |
| 3 | Classical search system and command center | Working; person search passed in 3 of 5 validation buildings |
| 4 | Record demonstrations and train the VLA | In progress: recording and cloud training both tested, no trained model yet |
| 5 | Improve the VLA with corrections and richer commands | Planned |
| 6 | Final evaluation on the unseen test buildings | Planned |

### Known limitations

- **The room-by-room search still uses the building's floor plan.** Exploring without a room plan works on one floor, but not yet across stairs.
- **Position drift** can still pass the 0.3 m target. In the latest test-building flight it reached 0.39 m on floor 2, and the search stopped early.
- **People who are lying down or partly hidden** are sometimes missed.
- **Repeated take-offs at the entrance** can make the drone swing sideways, because the flat front wall gives the LiDAR little to hold on to.
- **Commands are matched by keywords** for now. Understanding free language is the VLA's job.

## Getting started

### Requirements

| | Version used |
|---|---|
| Operating system | Ubuntu 22.04 |
| Graphics card | NVIDIA RTX 3050, 4 GB (below Isaac Sim's official minimum, but it works here) |
| Memory | 16 GB |
| Simulator | Isaac Sim 5.1 with Pegasus Simulator 5.1.0 |
| Autopilot | PX4 v1.14.3 |
| Robotics framework | ROS 2 Humble |

### Setup

There is no one-step installer yet. The simulator, autopilot and FAST-LIO2 are not part of this repository.

1. Install Isaac Sim, Pegasus Simulator and PX4 into `sim/`, and clone FAST-LIO2 into `ws/src/`. The exact versions and small changes are listed in [sim_patches/README.md](sim_patches/README.md).
2. Build the ROS workspace:
   ```bash
   cd ws && source /opt/ros/humble/setup.bash && colcon build
   ```
3. Create the people models and the 3D buildings:
   ```bash
   cd building && ./usdpy.sh make_people.py && python3 generate.py
   ```
4. Put the YOLO weights file `yolov8n.pt` into `phase3/models/`.

### Run a search

```bash
cd phase3
source /opt/ros/humble/setup.bash && source ../ws/install/setup.bash
python3 gcs/server.py
```

Open http://localhost:8080, choose a building and press **Start stack**. When the log says "Commander ready", type a command:

| Command | What the drone does |
|---|---|
| `search floor 2` | Searches every room on that floor |
| `search the building` | Searches all five floors |
| `explore this floor` | Explores the current floor using only the building's outline |
| `go home` | Flies back along its own path and lands |
| `resume` | Continues the last search after a battery change |

The [command reference](docs/commands.md) lists every script, including the tests and scoring tools.

## Repository layout

| Folder | Contents |
|---|---|
| [`phase1/`](phase1) | Simulator start-up, drone model and sensors |
| [`building/`](building) | Building generator, route planner and radio model |
| [`phase3/`](phase3) | Position, mapping, safety filter, person finder and commander |
| [`phase3/gcs/`](phase3/gcs) | Command center web page and server |
| [`phase4/`](phase4) | Demonstration recorder and VLA training |
| [`docs/`](docs) | Command reference and pictures |
| [`sim_patches/`](sim_patches) | Changes made to third-party software |

## Further reading

- [Engineering log](issues_faced.md): the problems met so far, how each was investigated, and what fixed it
- [Command reference](docs/commands.md): how to run each part on its own
- [Demonstrations and VLA training](phase4/README.md): data format and training plan

## Built with

[Isaac Sim](https://developer.nvidia.com/isaac/sim) · [Pegasus Simulator](https://github.com/PegasusSimulator/PegasusSimulator) · [PX4](https://px4.io) · [ROS 2](https://docs.ros.org/en/humble/) · [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) · [Ultralytics YOLO](https://github.com/ultralytics/ultralytics) · [LeRobot and SmolVLA](https://huggingface.co/docs/lerobot/smolvla)

## Author

Bhavarth Kokane ([@Bhavarth257](https://github.com/Bhavarth257))
