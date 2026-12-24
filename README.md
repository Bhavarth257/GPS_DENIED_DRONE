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

## Architecture

The system is a set of small programs that talk over ROS 2. It has four parts: the simulator, the software onboard the drone, a simulated radio and the ground station.

```mermaid
flowchart TB
    subgraph SENSORS["Simulated sensors: Isaac Sim + Pegasus"]
        RANGE["Downward<br/>rangefinder"]
        LIDAR["LiDAR and<br/>motion sensor"]
        CAM["Colour and<br/>depth camera"]
    end
    subgraph DRONE["Onboard the drone"]
        LIO["FAST-LIO2<br/>movement from LiDAR"]
        FM["Drift correction<br/>floor_manager_node.py"]
        TP["Smooth position feed<br/>to_px4.py"]
        CMD["Commander<br/>commander.py"]
        PN["Person finder<br/>person_node.py"]
        PX4["PX4 autopilot"]
    end
    BODY["Simulated drone<br/>and building"]
    RADIO["Simulated radio<br/>link_model.py"]
    subgraph GROUND["Ground station"]
        GCS["Command center<br/>gcs/server.py"]
        WEB["Web page"]
    end
    RANGE --> FM
    LIDAR --> LIO
    LIDAR --> CMD
    CAM --> PN
    LIO --> FM
    FM --> TP
    FM --> CMD
    FM --> PN
    TP -->|position| PX4
    CMD -->|flight targets| PX4
    PX4 -->|motors| BODY
    CMD <--> RADIO
    PN --> RADIO
    RADIO <--> GCS
    GCS <--> WEB
    classDef sim fill:#dbeafe,stroke:#2563eb,color:#111827
    classDef drone fill:#dcfce7,stroke:#16a34a,color:#111827
    classDef radio fill:#fef3c7,stroke:#d97706,color:#111827
    classDef ground fill:#f3e8ff,stroke:#9333ea,color:#111827
    class RANGE,LIDAR,CAM,BODY sim
    class LIO,FM,TP,CMD,PN,PX4 drone
    class RADIO radio
    class GCS,WEB ground
    style SENSORS fill:none,stroke:#2563eb
    style DRONE fill:none,stroke:#16a34a
    style GROUND fill:none,stroke:#9333ea
```

Blue is the simulator, green runs on the drone, yellow is the radio and purple is the ground station.

Three rules shape the design:

- **One program flies the drone.** During a search, only the commander sends flight targets to PX4, so two programs can never fight over the controls.
- **The drone does not navigate by the true position.** The simulator's true position is used for measuring errors, warnings and the radio model.
- **Everything between the drone and the operator goes through the radio model.** The link weakens with distance and walls, and the drone keeps working when it drops.

### The programs

| Program | Job | Main inputs | Main outputs |
|---|---|---|---|
| **FAST-LIO2** | Estimates movement from the LiDAR and motion sensor | `/lidar/points`, `/imu/data` | `/Odometry`, `/cloud_registered` |
| **Drift correction** | Works out the floor and removes drift, using floor height, places seen before and wall directions | `/Odometry`, `/cloud_registered`, `/rangefinder/range` | `/drone/odom`, `/drone/floor` |
| **Smooth position feed** | Gives PX4 the corrected position without sudden jumps, in place of GPS and compass | `/Odometry`, `/drone/odom` | MAVLink odometry |
| **Person finder** | Finds people with YOLO, places them with the depth image, and merges repeated sightings | Camera images, `/drone/odom` | `/drone/person_report`, `/drone/video` |
| **Commander** | Turns text commands into flights, and flies home while the battery still allows it | `/drone/command`, `/lidar/points`, `/drone/odom` | MAVLink targets, `/drone/status`, `/drone/map_delta` |
| **Radio model** | Delays or loses messages according to link quality | `/drone/...`, `/gcs/command` | `/gcs/...`, `/drone/command` |
| **Command center** | Starts and stops all the programs, and shows the web page | `/gcs/...` | `/gcs/command`, `/gcs/teleop` |

### Inside the commander

```mermaid
flowchart LR
    T["Text command"] --> U["Read the command"]
    U --> S["Room search<br/>route.py"]
    U --> E["Explore<br/>explore.py"]
    U --> H["Go home<br/>own path back"]
    K["Manual control"] --> F
    MAP["Map of each floor<br/>mapper.py"] --> E
    S --> D["Door centring<br/>door_finder.py"]
    E --> F["Safety filter<br/>safety_filter.py"]
    H -->|level flight| F
    H -->|stairs| P
    D --> P["PX4 autopilot"]
    F --> P
    classDef box fill:#dcfce7,stroke:#16a34a,color:#111827
    classDef io fill:#f3f4f6,stroke:#6b7280,color:#111827
    class U,S,E,H,D,F,MAP box
    class T,K,P io
```

- **Room search** follows a route planned from the building's floor plan. Before each door, the drone finds the middle of the doorway in the LiDAR scan and lines up with it.
- **Exploring, manual control and level flight home** pass through the safety filter, which slows the drone near obstacles.
- **The map** divides each floor into 10 cm cells and is built while flying.

### From demonstrations to the VLA

The classical system is the teacher. Its flights are recorded, and the VLA learns to fly from the same text commands. The dashed part is planned.

```mermaid
flowchart LR
    A["Commander flies<br/>a search"] --> B["Record<br/>demo_recorder.py"]
    B --> C["Convert<br/>to_lerobot.py"]
    C --> D["Train SmolVLA<br/>on Kaggle"]
    D -.-> E["VLA flies<br/>the drone"]
    E -.-> F["Safety filter"]
    F -.-> G["PX4 autopilot"]
    classDef now fill:#dcfce7,stroke:#16a34a,color:#111827
    classDef later fill:#f3f4f6,stroke:#6b7280,color:#111827,stroke-dasharray:5 5
    class A,B,C,D now
    class E,F,G later
```

### Command center

The operator works from a web page with the live map, camera, people found, drone status and mission log. The drone takes typed commands; after typing `teleop` it is flown with the keyboard.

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
| 4 | Record demonstrations and train the VLA | In progress: first model trained on 20 flights. Its first flight in a new building entered 1 of 9 rooms; it is being improved |
| 5 | Improve the VLA with corrections and richer commands | Planned |
| 6 | Final evaluation on the unseen test buildings | Planned |

### Known limitations

- **The room-by-room search still uses the building's floor plan.** Exploring without a room plan works on one floor, but not yet across stairs.
- **Position drift** can still pass the 0.3 m target. In the latest test-building flight it reached 0.39 m on floor 2.
- **People who are lying down or partly hidden** are sometimes missed.
- **Repeated take-offs at the entrance** can make the drone swing sideways, probably because the flat front wall gives the LiDAR little to hold on to. Demonstration flights therefore use one take-off each.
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

Every source file in the project. Folders of results and generated data are shown as one line.

```text
indoor_drone/
├── README.md                             This page
├── issues_faced.md                       Engineering log: every problem and its fix
├── .gitignore                            Files kept out of the repository
│
├── docs/
│   ├── commands.md                       Command reference
│   └── images/                           Pictures used on this page
│
├── phase1/                               SIMULATOR, DRONE AND SENSORS
│   ├── start.sh                          Open the simulator with the drone
│   ├── stop.sh                           Close the simulator and its autopilot
│   ├── stop_px4.sh                       Stop only this project's autopilot
│   ├── run_drone.py                      Load the drone, building and PX4
│   ├── sensors.py                        LiDAR, camera, motion sensor, rangefinder
│   ├── raycast_lidar.py                  The LiDAR itself, by ray tracing
│   ├── fly_waypoints.py                  First test flight: a 2 m square
│   ├── run_test.sh                       Run that test flight automatically
│   ├── check_flight.py                   Compare flown path with planned path
│   ├── check_sensors.py                  Compare sensor readings with a known room
│   ├── check_timing.py                   Measure each sensor's time error
│   ├── check_exit.py                     Final check of phase 1
│   ├── x500/                             Drone model
│   │   ├── build_x500.py                 Builds the model from PX4's own files
│   │   ├── x500.usd                      The finished 3D model
│   │   └── 10050_isaac_x500              Older copy of the PX4 settings
│   └── logs/                             Logs and photos of the first flights
│
├── building/                             BUILDINGS AND RADIO
│   ├── dataset.yaml                      The 55 buildings and how they are split
│   ├── generate.py                       Makes all the buildings
│   ├── layout.py                         Places rooms, doors, stairs, furniture, people
│   ├── make_usd.py                       Turns a layout into a 3D scene
│   ├── make_people.py                    People: standing, sitting, lying, crouching
│   ├── make_textures.py                  Surface pictures for walls and floors
│   ├── usdpy.sh                          Runs a script with Isaac Sim's 3D library
│   ├── draw_plan.py                      Draws the floor plans
│   ├── look_building.py                  Opens a building and photographs it
│   ├── route.py                          Plans a route through every door and room
│   ├── fly_building.py                   Flies the route and measures the gaps
│   ├── fly_ten.py                        Flies ten buildings, one after another
│   ├── comms.py                          Radio model: link quality, lost messages
│   ├── comms.yaml                        Radio settings
│   ├── link_model.py                     Runs the radio model during a flight
│   ├── check_link.py                     Tests the radio program without a simulator
│   ├── test_buildings.py                 Automatic checks of all 55 buildings
│   ├── test_comms.py                     Automatic checks of the radio model
│   ├── worlds/                           The 55 buildings: data and floor plans
│   ├── textures/                         Surface pictures
│   └── flights/                          Results of the ten-building test
│
├── phase3/                               THE SEARCH SYSTEM
│   ├── commander.py                      Flies the drone from text commands
│   ├── gcs/                              Command center
│   │   ├── server.py                     Starts everything and serves the web page
│   │   └── static/
│   │       ├── index.html                The page
│   │       ├── app.js                    Live map, camera, status and typed commands
│   │       └── layout.js                 Movable panels
│   ├── floor_manager_node.py             Drift correction during a flight
│   ├── floor_manager.py                  Which floor, and the correct height
│   ├── loop_closure.py                   Corrects drift from known places and walls
│   ├── hover_hold.py                     Stops sliding while the drone hovers
│   ├── to_px4.py                         Gives PX4 the corrected position
│   ├── fastlio_x500.yaml                 FAST-LIO2 settings in use
│   ├── mapper.py                         Map of each floor
│   ├── mapper_node.py                    Shows the map in RViz
│   ├── live.rviz                         RViz screen layout
│   ├── explore.py                        Chooses where to explore next
│   ├── explore_fly.py                    Exploration test flight
│   ├── door_finder.py                    Finds the middle of a doorway
│   ├── safety_filter.py                  Keeps the drone away from obstacles
│   ├── person_finder.py                  Person detection and position
│   ├── person_node.py                    Person finder during a flight
│   ├── score_people.py                   Scores the people found
│   ├── eval_lio.py                       Scores the position against the truth
│   ├── record_flight.sh                  Records the sensors during a flight
│   ├── record_all.sh                     Records several buildings
│   ├── run_lio.sh                        Runs FAST-LIO2 on a recording
│   ├── lio_log.py                        Saves FAST-LIO2's positions to a file
│   ├── replay_node.py                    Tests drift correction on a recording
│   ├── test_val.sh                       Tests all recordings and sums up
│   ├── check_bag_imu.py                  Checks a recording's motion sensor
│   ├── check_bag_lidar.py                Checks a recording's LiDAR
│   ├── try_lio_settings.sh               Tries other FAST-LIO2 settings
│   ├── compare_lio.py                    Compares old and new settings
│   ├── fastlio_imu_true.yaml             Settings tried: realistic sensor noise
│   ├── exp_A_log.yaml                    Settings tried: coarse map
│   ├── exp_B_fine.yaml                   Settings tried: fine map
│   ├── exp/                              Results of those two tests
│   ├── runs/                             Results of flights and tests
│   └── *.log                             Recording logs
│
├── phase4/                               DEMONSTRATIONS AND VLA TRAINING
│   ├── README.md                         Data format and training plan
│   ├── run_demos.py                      Flies searches and records them
│   ├── record_all.sh                     Records the whole flight plan while the charger is in
│   ├── demo_recorder.py                  Records camera, map, position and actions
│   ├── to_lerobot.py                     Converts recordings to a LeRobot dataset
│   ├── phrases.txt                       Sentences the VLA is trained with
│   ├── phrases.py                        Checks that list
│   ├── make_kaggle_notebook.py           Writes the training notebook
│   ├── kaggle_train_smolvla.ipynb        Trains SmolVLA on Kaggle
│   ├── map_marks.py                      Draws seen floor and path on the map picture
│   ├── vla_server.py                     Runs the trained model
│   ├── vla_commander.py                  Lets the model fly the drone
│   └── check_vla.py                      Compares the model with the expert
│
├── sim_patches/                          CHANGES TO THIRD-PARTY SOFTWARE
│   ├── README.md                         Versions and how to apply the changes
│   ├── pegasus_configs.diff              Points Pegasus at this project's PX4
│   └── 10050_isaac_x500                  PX4 settings for this drone
│
├── ws/src/                               ROS 2 WORKSPACE
│   └── livox_ros_driver2/                Message types FAST-LIO2 needs to build
│
├── isaac_test/                           First load test of the simulator
│
└── learn_isaac/                          RViz layout from learning the simulator
```

Some folders are not in the repository because they are large, generated or third-party: the simulator and autopilot (`sim/`), FAST-LIO2 (`ws/src/FAST_LIO/`), the YOLO weights (`phase3/models/`), the 3D building and people models, sensor recordings (`phase3/bags/`) and recorded demonstrations (`phase4/demos/`). [Setup](#setup) explains how to get what you need for a search.

## Further reading

- [Engineering log](issues_faced.md): the problems met so far, how each was investigated, and what fixed it
- [Command reference](docs/commands.md): how to run each part on its own
- [Demonstrations and VLA training](phase4/README.md): data format and training plan

## Built with

[Isaac Sim](https://developer.nvidia.com/isaac/sim) · [Pegasus Simulator](https://github.com/PegasusSimulator/PegasusSimulator) · [PX4](https://px4.io) · [ROS 2](https://docs.ros.org/en/humble/) · [FAST-LIO2](https://github.com/hku-mars/FAST_LIO) · [Ultralytics YOLO](https://github.com/ultralytics/ultralytics) · [LeRobot and SmolVLA](https://huggingface.co/docs/lerobot/smolvla)

## Author

Bhavarth Kokane ([@Bhavarth257](https://github.com/Bhavarth257))
