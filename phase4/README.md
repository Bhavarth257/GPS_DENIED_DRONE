# Phase 4: demonstrations and VLA training

Plan's exit check: **the VLA completes a single-floor search on the validation buildings.**

The classical stack (Phase 3) is the expert. It flies missions from text commands; a recorder keeps what it saw and what it did.
The VLA learns to do the same from the same text.

## What one demonstration holds (`demo_recorder.py`)

| Part | What | Size |
|---|---|---|
| task | the command as typed: "search floor 2" | text |
| front | camera picture | 320 x 180, 10 per simulated second |
| map | mapped area around the drone, nose up, this episode's path in blue | 128 x 128 px = 12.8 m |
| state | x, y, z (building frame), sin and cos of heading, floor, battery | 7 numbers |
| action | forward, left, up (m/s), turn (rad/s), in the drone's own frame | 4 numbers |

- The action is what PX4 would fly from the commander's target: feed-forward velocity + 1.0/s x (target - position).
  At run time the VLA sends the same kind of velocity command, through the safety filter.
- Why a map picture too: a camera alone cannot tell which rooms are already searched. The map gives the VLA that memory.
  It is made by our own mapper from the LiDAR, so it is fair (no building plan, no true position).

## Steps

1. **Recorder** (done, checked offline): one episode per command, ends on "Finished searching", landing, error or a new command.
2. **Demo runner** (next): for each training building, start the stack with the recorder, send a command, wait, land, stop.
   Commands in several phrasings ("search floor 2", "search the second floor", "look for people on floor two").
3. **Pilot data:** 10 training buildings, floors 0 and 1 = 20 single-floor searches, about 8 hours of simulation.
4. **Convert** (`to_lerobot.py`): demo folders -> LeRobot dataset (`LeRobotDataset.create`, `add_frame`, `save_episode`, `finalize`).
5. **Train SmolVLA** on the pilot data, check it on one validation floor, then collect the rest (40 buildings).
6. **pi0.5** on the same dataset, on a bigger GPU.
7. **VLA pilot node:** camera + map + state + text in, velocity out, safety filter always on.

## Compute: where training runs

SmolVLA fine-tuning needs about 10-16 GB of GPU memory (LeRobot hardware guide; vision encoder frozen, small batch).
The laptop's RTX 3050 has 4 GB, so **training cannot run on the laptop**. Options: a university GPU, a free cloud GPU
(Kaggle or Colab, 16 GB T4, time-limited), or a rented one. The laptop collects the data (it needs the simulator anyway)
and runs the trained model. pi0.5 needs more (about 22 GB+ for LoRA, to be checked when we get there).

## Budget

A single-floor search takes about 8-12 simulated minutes, about 20-28 minutes of real time (the simulator runs at ~0.43x).
40 buildings x 5 floors = 200 searches would be about 80 hours. Start with the pilot (20) and see what the VLA needs.
