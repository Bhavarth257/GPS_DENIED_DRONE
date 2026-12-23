# Phase 4: demonstrations and VLA training

Plan's exit check: **the VLA completes a single-floor search on the validation buildings.**

A search counts as completed when the drone enters at least 80% of the floor's rooms, touches nothing, and comes back to the start by itself. This rule was fixed on 2026-12-23, before the first VLA flight.

The classical stack (Phase 3) is the expert. It flies missions from text commands; a recorder keeps what it saw and what it did.
The VLA learns to do the same from the same text.

## What one demonstration holds (`demo_recorder.py`)

| Part | What | Size |
|---|---|---|
| task | the command as typed: "search floor 2" | text |
| front | camera picture | 320 x 180, 10 per simulated second in the finished dataset |
| map | mapped area around the drone, nose up, this episode's path in blue | 128 x 128 px = 12.8 m |
| state | x, y, z (building frame), sin and cos of heading, floor, battery | 7 numbers |
| action | forward, left, up (m/s), turn (rad/s), in the drone's own frame | 4 numbers |

- The action is what PX4 would fly from the commander's target: feed-forward velocity + 1.0/s x (target - position).
  At run time the VLA sends the same kind of velocity command, through the safety filter.
- Why a map picture too: a camera alone cannot tell which rooms are already searched. The map gives the VLA that memory.
  It is made by our own mapper from the LiDAR, so it is fair (no building plan, no true position).

## Steps

1. **Recorder** (`demo_recorder.py`): done, tested in flight. One episode per command; it ends on "Finished searching", landing, an error or a new command.
2. **Demo runner** (`run_demos.py`): done, tested in flight. One flight per floor, with a fresh start of the simulator: it sends commands in varied phrasings and records them. A failed flight is tried once more, and a restart continues where it stopped. Some searches are called home partway, so going home is a real flight.
3. **Converter** (`to_lerobot.py`): done. Turns the recordings into a LeRobot dataset with an even 10 frames per second.
4. **Training on Kaggle** (`kaggle_train_smolvla.ipynb`): tested with a 200-step run. No useful model yet.
5. **Pilot data** (recorded 2026-12-23): 10 training buildings, floors 0 and 1 = 20 single-floor flights, 4.6 hours, 120 simulated minutes. Half of them were called home partway. Checks: issue 52.
6. **VLA pilot** (`vla_server.py`, `vla_commander.py`, `check_vla.py`): written, tested only with a pretend drone and model. Not flown yet.
7. **Train SmolVLA** on the pilot data, check it on one validation floor, then record the remaining training buildings.
8. **First VLA flight** on one validation floor, safety filter always on.
9. **pi0.5** on the same dataset, on a bigger GPU.

## Compute: where training runs

SmolVLA trains on a free Kaggle GPU (Tesla T4, 16 GB), so the laptop stays free for the simulator.

| Where | Batch size | GPU memory | Speed |
|---|---|---|---|
| Laptop, RTX 3050 4 GB | 8 | 2.9 GB | 13 samples per second |
| Kaggle, Tesla T4 16 GB | 32 | 8.9 GB | about 14 samples per second, including start-up and saving |

- The T4 needs the vision-language part in fp32 with fp16 mixed precision. With the default bf16 it was four to five times slower.
- A run of 15,000 steps should take about 9.5 hours, within Kaggle's 12-hour session limit.
- pi0.5 needs more memory (about 22 GB or more, still to be checked).

How these numbers were found: [engineering log](../issues_faced.md), entries 45 to 47.
