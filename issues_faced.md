# Issues faced

Every problem we hit, how we looked into it, and how we solved it. Newest phase last. "Open" means not solved yet.

---

## Setup (before Phase 1)

### 1. The laptop is below Isaac Sim's minimum
- **Problem:** Isaac Sim 5.1 asks for a graphics card with more memory than the RTX 3050 (4 GB) in this laptop.
- **Approach:** tried it anyway with a small window and few sensors, and watched graphics memory.
- **Solution:** it works. It uses about 2.6 GB of graphics memory, and `start.sh` caps the simulator at 12 GB of RAM so the laptop never freezes.
- **Cost:** the simulator runs at 0.6–0.8× real time, so tests take longer than the flight itself.

### 2. ROS 2 Jazzy needs a newer Ubuntu
- **Problem:** the plan says ROS 2 Jazzy, which needs Ubuntu 24.04. The laptop has Ubuntu 22.04.
- **Approach:** checked which ROS 2 versions Isaac Sim 5.1 supports on 22.04.
- **Solution:** used ROS 2 Humble, which Isaac Sim ships with. Nothing in the plan needs Jazzy.

### 3. Newest QGroundControl does not run on Ubuntu 22.04
- **Problem:** QGroundControl 5.1.5 needs a newer system library than Ubuntu 22.04 has.
- **Solution:** used QGroundControl 5.0.8, which works with PX4 v1.14.3.

### 4. Crash reports were sent to NVIDIA automatically
- **Problem:** Isaac Sim crashed twice while being set up, and each time it uploaded a crash report to NVIDIA on its own.
- **Solution:** turned the crash reporter off (`enable_crashreporter: False` in `run_drone.py`).

---

## Phase 1: the drone in the simulator

### 5. Isaac Sim's own LiDAR gave broken scans
- **Problem:** the built-in RTX LiDAR lost about every third piece of each scan and repeated an old piece instead, even through Isaac's own scan collector.
- **Approach:** compared its points with the known walls; the missing and repeated pieces showed clearly.
- **Solution:** wrote our own LiDAR (`phase1/raycast_lidar.py`). It shoots rays at the 3D scene on the graphics card (NVIDIA Warp), with the pattern of a Livox Mid-360: 360° around, −7° to +52° up, 200,000 points per second, with range noise.
- **Result:** half of all points are within 0.9 cm of the true wall, 95% within 3.1 cm.

### 6. PX4 sometimes started upside down and would not take off
- **Problem:** after some restarts PX4 believed the drone was 122 m below ground and refused to fly.
- **Approach:** printed the first accelerometer readings PX4 received. They showed −178 m/s²: the drone dropping onto the ground when the simulator places it, and the bump when it lands.
- **Solution:** PX4 now gets no sensor data for the first 0.5 s, until the drone stands still (`SettledPX4` in `run_drone.py`).
- **Result:** 6 out of 6 restarts came up level.

### 7. A check said "landed" although the drone never flew
- **Problem:** the timing check reported success for a flight that never left the ground.
- **Solution:** the check now fails if the drone did not climb.

### 8. Camera pictures were stamped too early
- **Problem:** each camera picture carried a time 22 ms earlier than the moment it showed.
- **Approach:** flew past a known object and compared where it appeared with where the drone really was (`check_timing.py`).
- **Solution:** add 22 ms to every camera time stamp (`CAM_TIME_FIX` in `sensors.py`).
- **Result:** all 88 moving pictures within ±10 ms.

### 9. The pilot asked the drone to climb before the motors were ready
- **Solution:** the pilot now waits until the drone hovers before sending the first target.

### 10. A propeller touched a door frame
- **Problem:** in the first full flight a propeller overlapped a door frame by 2 cm.
- **Approach:** logged the pilot's targets and the true position, and found the drone overshooting sideways before doorways.
- **Solution:** gentler position correction, telling PX4 the planned acceleration in advance, and stopping to settle in front of each doorway.
- **Result:** Phase 1 exit flight: all 11 doors and the stairwell, smallest gap 12.4 cm.

---

## Phase 2: buildings, people and radio

### 11. A fix for flickering door frames made doors too narrow
- **Problem:** to stop door frames flickering on screen, the first fix pulled the frame inwards, which made 0.9 m doors narrower.
- **Approach:** the building rule checker (`check()` in `layout.py`) caught it.
- **Solution:** moved the wall back instead of the frame.

### 12. Almost nobody was crouching
- **Problem:** only 7 of 352 people were crouching, because a crouching person needs a free spot that was rarely found.
- **Solution:** choose the pose first, then search for a spot that fits it.
- **Result:** 103 standing, 91 sitting, 81 lying, 81 crouching.

### 13. Ring-shaped buildings broke the route planner
- **Problem:** in ring buildings the entrance leads into a lobby, which the route planner did not expect.
- **Solution:** the route planner handles a lobby entrance.

### 14. Tests clashed with ROS
- **Problem:** `pytest` loaded ROS add-ons automatically and crashed.
- **Solution:** run tests with `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`.

### 15. Half of the ten-building check failed because the internet dropped
- **Problem:** 5 of the 10 flights failed with "no result". The simulator opened but never got ready.
- **Approach:** the simulator log showed it waiting four minutes for NVIDIA's online file store and then giving up. The laptop's internet had dropped at 01:33, just before the first failure.
- **Solution:** two things needed the internet at every start: Pegasus checking the online store's address, and Isaac's default floor, which is downloaded. Skipped the check and used a local floor with the same friction and bounce. Tested with the network switched off.
- **Result:** the 5 buildings were flown again: 10 of 10 passed.

### 16. A failed flight showed an old flight path
- **Problem:** when a flight never started, the check drew the previous building's path as if it were this one.
- **Solution:** the old path file is deleted before each flight, and the error now says "simulator did not start".

### 17. Very small gaps in some flights (open)
- **Problem:** in the Phase 2 flights the smallest gap between propeller and wall was 2.5 cm (test_02). That is too close for a real drone.
- **Plan:** make the pilot steadier before doorways. Self-localization (Phase 3) adds position error, so this matters more later.

---

## Phase 3: the drone finds its own position

### 18. FAST-LIO2 needs Livox's driver to compile
- **Problem:** FAST-LIO2 will not compile without Livox's message types, and Livox's driver needs Livox's hardware SDK.
- **Solution:** a tiny package (`ws/src/livox_ros_driver2`) with only the two message types. Our LiDAR's points use the Velodyne layout, which FAST-LIO2 reads directly.

### 19. Long jobs stopped when the terminal session closed
- **Problem:** a 30-minute sensor flight stopped after 3 minutes, leaving an unusable recording.
- **Approach:** the programs had been started from inside the session, so closing the session closed them too.
- **Solution:** long jobs now run as their own system service (`systemd-run --user`), so they keep going whatever happens to the session.

### 20. FAST-LIO2 does not stop on Ctrl+C
- **Problem:** a replay that took 11 minutes kept the script waiting for 7 hours, because FAST-LIO2 ignored the stop signal.
- **Solution:** `run_lio.sh` now stops it with a harder signal.

### 21. Height error grows with each floor (solved on recorded flights)
- **Problem:** first FAST-LIO2 test, on validation building val_04: sideways error stays under 0.17 m on every floor, but height error grows floor by floor. On floor 4 the drone thinks it is about 33 cm lower than it is (worst 0.71 m). The target is under 0.3 m on every floor.
- **What we know:**
  - Climbing the stairs adds only about 5 cm of error in total.
  - The error builds up slowly while the drone flies level along a floor.
  - Back on the ground floor at the end, the error is only 6.5 cm.
  - The LiDAR looks only 7° below level, so it sees little of the floor right under the drone.
- **Plan:**
  1. Find the cause before changing anything. Check the recorded LiDAR points on floor 4 against the true walls, so a sensor fault is ruled out. Then re-run FAST-LIO2 with finer settings, to see if the error is in the settings.
  2. Fix it with the downward rangefinder, as the plan's floor manager. When the drone steps off the stairs onto a floor, remember that floor's height. On the floor, height = floor height + rangefinder reading. Skip readings over furniture or stairs, which show up as sudden jumps.
  3. Add loop closure (in the plan), so returning to a known place pulls the error back.
- **What we found (step 1):**
  - The LiDAR is right on every floor: the recorded points sit 0.8–0.9 cm from the true walls on floors 0 to 4, and floors and ceilings show 0.0 cm height offset (`check_bag_lidar.py`).
  - The motion sensor (IMU) is right too: its average error is exactly the small offset we built in on purpose (under 0.03 m/s², about 0.1°/s), the same in level flight and on the stairs (`check_bag_imu.py`).
  - So the error is in FAST-LIO2. Its map slowly **tilts**: about 0.4° nose-down per stair climb, 1.9° at worst on floor 4. A 1.6° tilt means the "level" of the map is 55 cm off 20 m from the stairwell. That is why the error grew while flying along a floor, not while climbing.
  - FAST-LIO2's own gravity estimate did not tilt with the map (at most 0.7°), so it could not be used to straighten it.
- **Solution so far:**
  1. Finer FAST-LIO2 settings: every LiDAR point kept, 10 cm map grid instead of 20 cm. Mean error 0.25 → 0.20 m.
  2. Floor manager (`phase3/floor_manager.py`), using the downward rangefinder. Floor under the drone = LIO height − rangefinder reading. A real floor is level, so if the map's floor leans, the lean is the map's tilt. A tilted plane is fitted per floor, ignoring furniture and stairs (readings that jump away from the plane), and the tilt is removed from the height.
  3. Stair landings first counted as floors (9 "floors" in a 5-floor building), and on a landing the drone had no tilt correction. A new floor now needs steady ground more than 2.4 m from every known floor (floors are 3.0–3.6 m apart, landings only half that).
- **Result on val_04:** error per floor (ATE, the plan's measure) 0.09–0.12 m on every floor: **passes the 0.3 m gate**. Mean over the flight 0.09 m (was 0.25 m).
- **Then tested on the other validation buildings:** see #24 and #25. Two more problems showed up and were fixed. All four recorded buildings now pass (table in #25).
- **Still open:**
  - It runs on recorded flights only, not yet live in the drone.
  - Sideways error is not touched by the floor manager. On val_00 it reaches 0.29 m. Loop closure is the plan's fix for that.

### 22. Two tests at once would hear each other
- **Problem:** two FAST-LIO2 tests replaying the same recording at the same time would receive each other's data over ROS.
- **Solution:** each test runs on its own ROS channel (`ROS_DOMAIN_ID`), so they can run side by side and save time.

### 23. One validation flight never took off: "PX4 thinks the drone is tilted"
- **Problem:** val_01's recording stopped after 2 minutes with this message, so there was nothing to test.
- **Approach:** the true pose in the recording shows the drone sitting perfectly level the whole time. Only PX4's first attitude guess was off, for a few seconds after start.
- **Solution:** the pilot now waits up to 60 s for PX4 to report level, instead of giving up on the very first reading (`building/fly_building.py`).
- **Result:** val_01 recorded again and flown fully: 33 of 33 doors.

### 24. FAST-LIO2's height drift did not always come back (val_03)
- **Problem:** on val_03, FAST-LIO2 was still 0.6 m too low when the drone came back down to floors 1 and 0. The floor manager only recognised a known floor within 0.5 m, so it took them for two new floors (7 "floors" in a 5-floor building), and floor 0 failed (ATE 0.30 m, worst 0.67 m).
- **Approach:** a floor change is a big step (2.4 m or more) over a few seconds of stairs. Over such a short time FAST-LIO2's drift hardly changes, so the size of the step is trustworthy even when the absolute height is not.
- **Solution:** the floor manager keeps a **drift** value (LIO ground minus the floor's height from its first visit). A floor change is detected from the step size. The floor reached is matched to a known floor within 1.0 m (floors are at least 3.0 m apart), and on arrival the drift is reset to fit that floor. While flying over a floor seen before, the drift slowly follows the rangefinder.
- **Result:** 5 floors found, in the right order, in every building.

### 25. FAST-LIO2 sometimes snaps back by half a metre
- **Problem:** after #24, the end of val_04 got worse: 0.5 m error. Near the end, FAST-LIO2 jumped up 0.5 m within 4 seconds, when it re-locked onto the part of its map it built at the start. The floor manager thought "the ground moved by 0.5 m, so something is under the drone" and ignored it.
- **Approach:** the two cases look different in the rangefinder. Furniture, a person or a stair edge makes the rangefinder **jump** from one reading to the next (its noise is only 1 cm). LIO drift moves the ground **smoothly** while the rangefinder stays steady.
- **Solution:** if the ground moves off the floor smoothly, with no rangefinder jump since the last good reading, it is drift and is followed within about half a second. After a jump, readings are ignored until the drone is back over plain floor.
- **Result:** error per floor (ATE), floor manager on, FAST-LIO2 fine settings:

  | Building | Floors found | Worst floor ATE | Worst single moment | Without floor manager |
  |---|---|---|---|---|
  | val_00 | 5 of 5 | 0.24 m | 0.32 m (sideways) | 0.29 m ATE, 0.51 m worst |
  | val_02 | 5 of 5 | 0.06 m | 0.10 m | 0.24 m ATE, 0.53 m worst |
  | val_03 | 5 of 5 | 0.10 m | 0.17 m | 0.51 m ATE (fails), 0.83 m worst |
  | val_04 | 5 of 5 | 0.16 m | 0.22 m | 0.51 m ATE (fails), 0.81 m worst |
  | val_01 (fair test) | 5 of 5 | 0.10 m | 0.21 m | 0.46 m ATE (fails), 0.99 m worst |

  **All 5 validation buildings pass the 0.3 m gate on every floor.** The stair-exit moments of #21 (0.32 m and 0.43 m) are gone.
- **Careful:** these rules were made while looking at these same buildings. val_01, recorded after the rules were fixed, is the first fair test, and it passed (FAST-LIO2 alone failed it badly). The furniture rule has not been tested over much furniture yet, because the pilot mostly flies corridors.

### 26. The live floor manager would forget rangefinder readings if FAST-LIO2 fell behind
- **Problem:** the live floor manager only remembered the last 20 s of rangefinder readings. If FAST-LIO2 ever answered later than that, the reading it needed would be gone.
- **Approach:** first we blamed FAST-LIO2, because a replay asked to run at 2x only reached about 0.8x. Playing the recording with nothing else running was just as slow (0.86x), so the slow part was the replay, not FAST-LIO2, which kept pace with it. Lesson: measure each program alone before blaming one.
- **Solution:** the live node (`phase3/floor_manager_node.py`) uses the rangefinder reading from the moment of each FAST-LIO2 position, remembers 3 minutes of readings, and prints how many seconds behind it is.
- **Result:** on four recorded flights its heights match the offline version within 0.01 cm, even with 60 s of delay. Live flight: see #28.

### 27. Merge leftovers in the README
- **Problem:** the first `git pull` joined our README with the one GitHub had made, and left the markers `<<<<<<<`, `=======` and `>>>>>>>` in the file.
- **Solution:** removed them. After any merge conflict, search for `<<<<<<<` before committing.

### 28. First live flight: floor manager works, sideways drift does not
- **Test:** 2026-12-21, val_04, FAST-LIO2, the floor manager and RViz all running while the drone flew the full tour. The pilot still used the simulator's true position.
- **Result, floor manager on:** passes the 0.3 m gate on every floor, but only just on floor 0. All 5 floors followed, 0.0 s behind at landing. Scored on one position per second, not ten as in #25.

  | Floor | ATE with floor manager | ATE of FAST-LIO2 alone | Worst sideways error |
  |---|---|---|---|
  | 0 | 0.26 m | 0.70 m | **0.46 m** |
  | 1 | 0.12 m | 0.50 m | 0.26 m |
  | 2 | 0.10 m | 0.55 m | 0.18 m |
  | 3 | 0.07 m | 0.58 m | 0.16 m |
  | 4 | 0.14 m | 0.65 m | 0.14 m |

- **What we saw:** on the way up, the height gap is almost zero at the stairs and grows along the corridor, so FAST-LIO2's map is **tilted**, more on each floor (about 0.8, 1.6 and 2.0 degrees on floors 1 to 3).
- **Problem:** we expected FAST-LIO2 to snap back onto its first walls on floor 0, as it did in the recorded flight (#25). It did not: it landed with 1.09 m of height error and 0.45 m sideways. The floor manager removed the height error (0.01 m left) but cannot touch the sideways error.
- **Likely cause, not proven:** the height error on the way down was about 1.0 m here and 0.5 m in the recorded flight. FAST-LIO2 only matches points to map that is close by, so with 1 m of error the old walls and floor may be too far off to lock onto.
- **Next:** loop closure, to recognise a place seen before and correct the whole path, sideways too.

### 29. Loop closure: fixing the sideways drift
- **Problem:** the floor manager cannot fix sideways drift (0.46 m in #28).
- **Approach** (`phase3/loop_closure.py`): keep a LiDAR scan about once per metre. When the drone returns near an old scan on the **same floor**, slide the new scan onto the old ones until the walls line up. Then correct the whole path, not only the last point (a "pose graph"). All floors look alike, so the floor number from the floor manager decides which scans may be compared.
- **Bug on the way:** the first version made things worse, up to 2 m of error. Straightening a floor's tilt also spun the heading by up to 90 degrees, because "turn this arrow upright" has many answers and the library picked one with a spin. Fixed by using the shortest turn. Lesson: checking every match against the true position showed the fault at once; the final path only said "bad".
- **Result on the 5 recorded flights:** 720 of 723 matches accepted, all within 4 cm of the truth. With 0.5 m of sideways slip added, to copy the live flight, through the real live node:

  | Building | Worst floor ATE, floor manager only | With loop closure | Landing error sideways |
  |---|---|---|---|
  | val_00 | 0.41 m | 0.25 m | 0.49 → 0.01 m |
  | val_01 | 0.41 m | 0.12 m | 0.51 → 0.01 m |
  | val_02 | 0.49 m | 0.07 m | 0.51 → 0.02 m |
  | val_03 | 0.43 m | 0.12 m | 0.50 → 0.01 m |
  | val_04 | 0.34 m | 0.07 m | 0.49 → 0.01 m |

- **Checked with real FAST-LIO2 running** (first 3 minutes of val_02 and val_04, replayed): 38 of 38 matches accepted, all within 2.5 cm of the truth. An earlier short test showed 0.1-0.3 m, because it compared places up to 6 m apart to save time; the normal limit is 2.5 m.
- **Without added slip** it changes little (within 0.03 m per floor, slightly better or worse), because FAST-LIO2 had already found its way back in these recordings.
- **Limits:** it only helps once the drone comes back to a place. If the drift is over 2.5 m by then, it is not found (happened in one of 5 heavy-drift tests, val_03). val_00 keeps 0.2 m of error: FAST-LIO2 slipped along the corridor in the first minute and the whole map has that slip, so old and new scans agree with each other. Live flight: see #31.

### 30. Starting the simulator twice broke the first one
- **Problem:** `start.sh` was run a second time while the simulator was already open. It said "Another PX4 is already running", and the open simulator could not fly any more ("PX4 Exiting..." in its log).
- **Cause:** `start.sh` begins by stopping any old PX4 of this project. The second run stopped the PX4 of the open simulator, and only then checked whether something was running.
- **Solution:** `start.sh` now checks for an open simulator first, and stops with a clear message without touching it.

### 31. Second live flight: loop closure fixes the sideways drift
- **Test:** 2026-12-21, val_04 again, now with loop closure. The pilot still used the simulator's true position.
- **Result:** FAST-LIO2 drifted almost exactly as in #28 (1.04 m low and 0.40 m sideways on the ground after landing). With loop closure the sideways error there was 0.08 m. Kept pace: 0.0 s behind for the whole flight.

  | Floor | ATE, FAST-LIO2 alone | + floor manager | + loop closure | Worst sideways error, before → after loop closure |
  |---|---|---|---|---|
  | 0 | 0.47 m | 0.19 m | **0.05 m** | 0.48 → 0.18 m |
  | 1 | 0.47 m | 0.13 m | **0.09 m** | 0.30 → 0.17 m |
  | 2 | 0.55 m | 0.13 m | **0.08 m** | 0.22 → 0.10 m |
  | 3 | 0.57 m | 0.10 m | **0.09 m** | 0.18 → 0.11 m |
  | 4 | 0.71 m | 0.14 m | **0.10 m** | 0.17 → 0.09 m |

  One reading per second, take-off to landing, from `phase3/runs/val_04_live2.log`. **Every floor passes the 0.3 m gate.**
- **Biggest corrections:** 7 to 9 cm each, on the way down, when the drone came back to floors 3, 2 and 0.
- **Still open:** one building flown live so far (the other four only from recordings), and the pilot does not use this position yet.

### 32. In front of a flat wall, the drone slides while hovering
- **Problem:** in the first hover on its own position (no GPS, no compass), FAST-LIO2 slid 0.41 m along the front wall in about 15 s. Towards the wall it stayed within 2 cm. Later hovers slid up to 1 m. It is random: some hovers are fine.
- **Cause:** one long flat wall looks the same when you slide along it, so little fixes the position in that direction. Then it gets worse by itself: the position slides, the drone flies after it, and that movement confuses FAST-LIO2 more.
- **Tried first, did not work:** comparing each scan with scans from a few metres back (worse than FAST-LIO2: 8 cm error per step against 2-3 cm, because the new scan shows walls the old one never saw), and using loop closure every few seconds (nearly every match refused, because it compared with one thin scan from another height). One good hover made this look fixed; two more showed it was not. **Lesson: a random fault needs several tests.**
- **Solution** (`phase3/hover_hold.py`): after 4 s in one place, join five scans as an "anchor". Twice a second, slide the newest scan onto the anchor and take the slide off. From the same spot the view is the same, so window and door frames show the position along the wall to about 4 mm. The anchor is dropped when the height changes by 15 cm; keeping it during take-off and landing gave errors of 10-14 cm.
- **Result, recorded hover with a slide added:** 0.60 m slow slide leaves 0.03 m, 0.50 m in 5 s leaves 0.09 m. The five recorded tours are not changed.

- **Live result:** outside, in front of the flat wall, it is still not safe to hover for long: of two hovers in a row, the first was good and the second failed during take-off, where there is no anchor yet. Drone and position swung left and right together, 3.6 s per swing, growing. **Inside it is solid:** six stops of 45 s (lab, hall, stair landing, storage, near a wall, lounge) each moved less than 5 cm.
- **Rule until this is solved:** take off and go straight inside; do not hover or practise take-offs in front of the wall.

### 33. The drone flies on its own position: no GPS, no compass
- **What we built:** `phase3/to_px4.py` sends our position (FAST-LIO2 + floor manager + loop closure) to PX4 ten times a second. `./start.sh ... --own-position` switches GPS and compass off inside PX4. `fly_building.py --own` steers by PX4's position; the true position only measures.
- **Problem: jumps.** When a loop closes, our position jumps by up to 9 cm in one step, and the drone would lurch. Solution: PX4 gets FAST-LIO2's smooth movement, and the correction is let in at no more than 0.25 m/s.
- **Problem: PX4 1.14 ignores positions labelled "LIDAR"** ("estimator_type 7 unsupported"). We label them VISION; for PX4 it only means "position from outside".
- **Result on val_04:** the full tour passed twice, 27 of 27 doors and all 8 stairs, nothing touched. Own position typically 0.10-0.11 m wrong, worst 0.41 m (first flight) and 0.26 m (second). PX4 runs only 17-19 ms behind the truth.
- **Still weak:**
  - **Doors:** the smallest gap was 2.9 cm, then 1.1 cm, always in doors 0.90-1.00 m wide. The position is 5-12 cm wrong and the flying about 5 cm off, to the same side. A 0.90 m door leaves 15 cm beside the propellers. The drone must look at the door frame and centre itself (safety filter).
  - **Stairs:** the height is up to 0.39 m wrong for some seconds on the upper stairs.

### 34. Crash in the corridor building: the position slips along the corridor (doors solved by #35; the slip itself is still there)
- **Test:** val_00 (corridor style), flying on our own position. The drone hit the frame of door D008 (1.00 m wide) after about 2 minutes. The test then ended itself. **This building fails.**
- **Cause:** the position had slipped 0.26 m along the corridor, so the drone aimed beside the door. Smooth corridor walls say little about how far along it the drone is. The recorded val_00 flight had the same slip (0.2 m in the first minute), but there the pilot steered by the true position, so nothing happened.
- **Why loop closure does not help:** on the first way through a corridor there is no older scan to compare with.
- **Tried:** FAST-LIO2 was told our motion sensor is far noisier than it is (gyroscope variance 0.1; the real one is about 0.00003). With values close to the real noise (`acc_cov 0.004`, `gyr_cov 0.0001`), the worst slip in the first 89 s of the recording went from 0.17 to 0.10 m. Better, not solved, and only one run each, so the settings are **not changed yet**.
- **Tested on all five recordings** (`phase3/try_lio_settings.sh fastlio_imu_true.yaml imu`, table in `phase3/runs/compare_imu.txt`). The rule was set before the test: switch only if the worst sideways error of the full chain goes down in most buildings and no building gets more than 5 cm worse. Full chain, worst sideways: val_00 0.28 -> 0.23, val_03 0.17 -> 0.13, val_04 0.18 -> 0.17, but val_01 0.18 -> 0.21 and **val_02 0.12 -> 0.18** (6 cm worse). The height got better in four buildings, but val_04 got worse (worst floor 0.10 -> 0.13). Mixed result, so by our rule the settings are **kept** (`fastlio_x500.yaml` unchanged). Trusting the IMU more helps in the corridor but hurts elsewhere: a small error in the IMU adds up when it is trusted for longer.
- **Next:** (1) test these settings on all five recordings, (2) let the drone find the door opening with its LiDAR and fly through its middle, so that a position error of 10-25 cm no longer matters.

### 35. Door centring: the drone finds the door's middle with its LiDAR
- **Idea:** at doors, stop trusting the map position. The pilot stops 0.9 m in front of the door, finds the opening in the LiDAR scan (the wall is points, the door is the gap), slides sideways onto its middle and then flies straight through. A position error makes the door *look* off by the same amount, so it cancels out. Code: `phase3/door_finder.py`, `fly_building.py --centre`.
- **Safety rules:** the gap must be as wide as the door should be (within 15 cm), and the slide must be under 35 cm. Otherwise the pilot flies the plan as before.
- **Offline test:** `python3 door_finder.py val_00 --error 0.30 --yaw-error 2` gives the finder a position 30 cm wrong along the wall, with the heading 2° wrong, at every spot where the recorded drone stood in front of a door. Then it checks where the drone would really end up.
- **Problem:** 7 of 85 doors in val_00 were "not found", even with **no** position error: "no opening in the wall", or an opening narrower than the door. Drawing the points at those doors showed points inside the opening at about 2.0 m height. That is the wall above the door (it starts at 2.10 m). The drone tilts a little while stopping and its height is a few cm off, so these points slipped under the 2.0 m limit and split the gap.
- **Solution:** use only points from 0.9 m to **1.8 m** above the floor.
- **Result (30 cm + 2° error):** val_00 85/85, val_01 45/45, val_03 67/67, val_04 34/34 doors found. The drone would end up typically 0.4 cm and at worst 3.3 cm from the door's middle. val_02 65/66: the one refused door was 36 cm off, over the 35 cm limit (a correct refusal; real flights were at most 26 cm wrong).
- **Live flights, own position, no GPS or compass (`fly_building.py --own --centre`):**
  - **val_00 (the corridor building that crashed, #34): PASS.** 56/56 doors, 4/4 stairs, landed, smallest gap 7.0 cm. The LiDAR slides were -0.15 to +0.05 m (median -0.08): exactly the slip along the corridor that caused the crash, now measured and taken out at every door.
  - **val_04: PASS.** 27/27 doors, 8/8 stairs, smallest gap **9.3 cm** (before door centring: 2.9 and 1.1 cm). Position typically 0.10 m wrong, worst 0.27 m.
  - Results in `phase3/runs/own_position/val_00_centre*` and `val_04_centre*`.
- **Small bug found:** the pilot crashed on exit after saving its result ("terminate called without an active exception"): the ROS thread added for `--centre` was still running when Python closed. Fixed by stopping ROS and waiting for the thread.

### 36. The 3D map: nvblox does not fit, and a flat map lies
- **Choice:** the plan asks for nvblox (a GPU map) "or Voxblox/OctoMap as fallback". Our 4 GB GPU is full with Isaac Sim, so we wrote the fallback ourselves: `phase3/mapper.py` (CPU, 10 cm cells, one grid per floor) and `phase3/mapper_node.py` (live, `/map/grid` and `/map/frontiers` in RViz).
- **Check:** `python3 mapper.py val_04` builds the map from a recorded flight and compares it with the real building: are the walls right, and is anything marked free that is really solid (dangerous)?
- **Problem 1:** with a 0.3-2.0 m height band, 7-11% of "free" cells were really solid: **tables**. The LiDAR (at 1.38 m) looks over a 0.75 m table, and its rays marked the table's cells free. Solution: only the band the drone's body sweeps, 0.9-1.7 m. Lower things the drone flies over.
- **Problem 2:** still 1-3%: **stair steps**, 1.05 m cabinets, a person. Rays pass under a step or over a cabinet inside the band, and outvoted the hits. Solution, step 1: a cell hit in two scans is a wall, however many rays passed (safe; nothing moves in our buildings). Step 2, the real fix: **8 layers of 10 cm** instead of one flat cell. "Free" means seen empty in every layer; "wall" means hit in any layer. A flat map cannot say "free below 1.49 m, solid above".
- **Result (true position, all five buildings):** walls right 99.5-100%, free-but-really-solid (more than 10 cm inside something) 0.01-0.27%, 82-97% of each floor seen.
- **Live check, recorded scans fed into `mapper_node.py`:** 40 ms per scan, two scans a second.
- **Live flight (val_04, own position, map saved with `mapper_node.py --save`, scored with `mapper.py val_04 --load`):** walls right 88-96% (less sharp than with the true position: our position is ~10 cm wrong), free-but-really-solid 0.01-0.21%, 87-92% of each floor seen. 31-58 ms per scan.

### 37. Safety filter
- **What:** `phase3/safety_filter.py` sits between the pilot (later the VLA) and PX4. For every LiDAR point near the drone, the speed towards it may be at most `ALPHA x (gap - minimum)`: far away nothing changes, close by it may only approach slowly, at 3 cm not at all. Speed along a wall is never limited, so it can slide along walls and go straight through doors (a "control barrier function").
- **Why the live LiDAR and not the map:** a 0.90 m door leaves 7.7 cm beside the propellers, finer than a 10 cm map cell.
- **Check:** `python3 safety_filter.py val_04`: a simulated drone in the real building geometry with a deliberately bad pilot: it flies at 1 m/s straight into walls, and aims 20 cm beside the middle of every door.
- **Problem:** the first version (`ALPHA` 1.5) stopped 0.3 cm *into* the wall. The drone needs ~0.3 s to change speed, and with that delay the braking overshoots when `ALPHA > 1/(4 x delay) = 0.83`. Solution: `ALPHA = 0.6` (no overshoot for delays up to 0.4 s).
- **Result, all five buildings:** filter off: 200 of 200 wall runs crashed, 187 of 412 doors touched. Filter on: **0 crashed, 0 of 412 doors touched, all 412 got through**.

### 38. Frontier exploration
- **What:** `phase3/explore.py`: fly to the nearest place where known free space meets unknown, look, repeat (Dijkstra on the map, paths keep to the middle). This is the plan's classical baseline (method A) and the expert for the training data.
- **Check:** `python3 explore.py val_04 --floor 1`: a simulated drone with a simulated LiDAR (rays in the real building) explores one floor from where it comes in, with its commands going through the safety filter.
- **Problem 1: it never moved.** The LiDAR looks at most 7 degrees down, so the lowest layers near the drone are never seen: the ring around the drone stayed "unknown" and was always the nearest frontier, and flying there reveals nothing. Solution: the drone's own spot is free (it is there: `mapper.here()`), and planning needs the layers from 1.3 m up seen empty (low things are still caught as hits from farther away). Plus a guard: a goal the drone already stands on is crossed off.
- **Problem 2: fake walls in the open.** The simulated LiDAR ended rays that hit nothing at exactly 8 m, and the map took those ends for walls. A real LiDAR returns nothing there. Fixed in the simulation.
- **Problem 3: stopped at 85%.** The planner wanted 0.42 m of map clearance, but in a 0.90 m door the 10 cm map shows only 0.40-0.45 m, so some rooms looked unreachable. Solution: plan with the drone's radius only; exact door passing is the job of the door finder and the safety filter.
- **Result (val_04, all five floors):** 96% of each floor seen in 3-4.5 minutes, nothing touched (smallest gap 3.3 cm). Not yet: going up and down the stairs, and a live flight.
- **Live (`phase3/explore_fly.py`, floor 0 of val_04, own position): map -> explorer -> safety filter -> PX4, all in one program.**
  - **Try 1 failed:** after 3 m the drone landed by itself. The explorer's next goal was a few cm away; all its waypoints counted as "reached", and the program went round and round planning again *without sending PX4 any command*. PX4 lost the offboard commands and did what it should: a safety landing. Fixes: a goal within 0.3 m of the drone is crossed off (not only one it stands exactly on), and when there is nothing to fly, the program sends "hold here" instead of nothing.
  - **Try 2: PASS.** The drone explored floor 0 by itself in 156 s (simulated), saw **93.7%** of the floor, planned its way home through the map, and landed. Nothing touched; smallest gap **1.3 cm**, close to the filter's 3 cm minimum (the true gap is measured at the propellers, and the drone tilts a little while braking). Own position typically 0.09 m wrong, worst 0.13 m. The safety filter changed the explorer's command 2433 times: the explorer cuts corners, and the filter keeps it off the walls. Result in `phase3/runs/explore/`.
  - **Next:** a bigger gap near walls, exploring all floors (stairs), then the person tracker.

### 39. Person tracker
- **What:** `phase3/person_finder.py` + `phase3/person_node.py`. YOLO (yolov8n, 6.5 MB, already on this PC) draws boxes around people in the colour picture; the depth picture turns the pixels in each box into 3D points; the floor (lower than 8 cm) and the background (after a jump of more than 35 cm in distance) are thrown away; the middle of what is left, 12 cm further back (the camera only sees the front of the body), is the person. Sightings within 1 m on the same floor are one person (the plan's own rule); 3 sightings, one of them at least 50% sure, make a person "found".
- **Why on the CPU:** Isaac fills most of the 4 GB GPU. On the CPU (4 threads) YOLO takes 25 ms a picture, fast enough for every picture.
- **Measured twice:** each sighting is placed with our own position (what the real drone would report) and with the true position (the camera alone), so a big error can be traced to the camera or to the position. `phase3/score_people.py` pairs the people found with the real ones (gate: median error under 0.5 m).
- **Checks before flying:** a person-shaped cylinder in a made-up depth picture is located within 8-10 cm (the made-up body is thicker than a real one); the node checked with a fake camera (pictures in, boxed pictures out, results saved).
- **Live try 1 (val_04, own position, `fly_building.py --own --centre`): the flight passed (27/27 doors, 8/8 stairs), but 0 of 3 people found.** Only 13 boxes in 25 minutes, all weak guesses (at most 26% sure) at tiny far-away things, none a real person.
  - **Why no people:** the tour pilot never turns its nose (Phase 2 pilot, made to pass doors; the LiDAR sees all round so it never had to). The camera sees only 87 degrees in front. Checked on the true path: **none of the 3 people was ever in the camera's view**. Even looking the best way, each was in clear sight for only 2-7 s, from 3.7 m or farther: the tour goes door to door, not into the rooms. Searching needs the drone to look around in every room: the mission manager's job.
  - **Bug 1: 36% of pictures skipped as "no own position at picture time".** The position for a moment arrives a little after the picture (FAST-LIO2 needs time per scan), and the code gave up instead of waiting. Solution: pictures wait in a short queue until our position covers their moment.
  - **Bug 2: only about half the pictures used.** The colour and depth picture of one moment arrive one after the other, in either order; the code only looked for the colour picture when the depth one came, so when depth came first the pair was lost. Found with a fake camera: 146 pairs sent, 12 used. Solution: pair from both sides. Now 146 of 146.
- **Room search (`fly_building.py --search 10`, planner in `building/route.py`):** in every room the drone flies to a look spot and turns once (10 simulated seconds). Big or L-shaped rooms get more spots, added until nearly all the room is within 5 m of a spot with nothing tall in between: in val_04 the crouching person sat in a big hall whose single middle spot was 8.9 m away, beyond the depth camera's 8 m. val_04: 45 spots in 26 rooms.
- **Live try 2 (val_04, own position, `--centre --search 10`): PASS.** Flight: 27/27 doors, 8/8 stairs, 45 turns, landed, smallest gap 6.1 cm, 1536 s flown. Tracker: all 19381 picture pairs used, YOLO 42 ms each. **Found 2 of 3 people, median error 0.13 m with our own position (0.06 m with the true position), no false people.** Crouching person 0.10 m off (19 views), standing person 0.15 m off (99 views).
  - **Missed: the lying, partly hidden person (floor 1).** YOLO boxed something near them only 3 times, at most 29% sure (a person needs one box at least 50% sure), and the box held mostly a desk (top of the points 0.7 m, the desk's height), so the place found was 2 m off. The rooms are dim (see the saved picture `runs/person/val_04_search_views/person_1.jpg`) and a lying person behind desks shows little. Open: 3 people is too few to judge; the other four validation buildings have 34 more, most of them lying or partly hidden.

- **Problem: a partly hidden person placed 1.8 m too close (live, val_00, through the command center).** The crouching person behind a meeting table showed only their head above the table's far end (picture `runs/person/val_00_gcs_views/person_2.jpg`). YOLO's box covers the whole body, hidden part included, so the table and chairs in front were inside the box, and the rule "nearest group of points in the box" took the table for the person. The same person seen in the open was placed 3 cm off, so the wrong one became a second, false person.
  - **Solution:** use only the top 55% of the box (furniture hides people from below). Checked on a made-up depth picture with a full-body box: crouching behind a table 1.28 m off -> 0.08 m, sitting behind a table 0.53 -> 0.07 m, people in the open unchanged (0.07 m). `person_finder.LOCATE_MODE = "top"`.
  - Flights now also save the depth inside every box (`NAME_boxes.npy`), and `score_people.py NAME.json --relocate old|top|biggest` re-places every sighting with any rule, so locate rules can be compared on real flights without flying again.

### 40. Command center (GCS v1) and onboard commander
- **What:** `phase3/gcs/server.py` + `phase3/gcs/static/` (a page on http://localhost:8080) and `phase3/commander.py` (the plan's mission manager, on the drone). The page starts and stops the whole stack; shows the camera with YOLO's boxes, the map of every floor, the drone and its path, frontiers, people found with their pictures, the radio link, status and a mission log; takes buttons, text commands and teleop keys (W A S D, Q E, R F; let go = stop).
- **Why one commander:** switching between separate pilot programs leaves PX4 without targets for a second or two, and PX4 then lands by itself. The commander is the only program talking to PX4 and sends a target every simulated step; a mode is just where the targets come from. Every mode except the tested tour goes through the safety filter; teleop too.
- **Weak link, both ways:** everything between drone and station goes through the radio model (`building/link_model.py`, now also an uplink for commands). Video, status and old map pictures are dropped when the link is weak; person reports, events and commands wait and are resent. Teleop keys older than 0.3 s are thrown away, and the drone stops by itself 0.6 s after the last key, so a lost link means hover, not a runaway drone.
- **Text commands:** a plain word reader for now (`understand()` in commander.py: take off, land, hold, go home, teleop, search the building / floor N / floors 1 and 3, explore this floor, status). The VLA takes the same text in Phase 4, so the page does not change.
- **Go home without a floor plan:** back along the drone's own path, cutting out loops (where the path comes within 0.6 m of an older part of itself). Stairs are followed slowly as flown; level parts through the safety filter.
- **Problems found while building:** map pictures for all floors took up to 0.5 s, too long inside the flying loop: moved to their own thread, only changed floors sent. Teleop turning was ~100 deg/s by mistake (a fixed step instead of the real simulated step). The page wiped the map and people list when it picked its building. Radio checks updated for the new message types (12/12 unit tests pass).
- **Checks:** command reader on 19 sentences; the server and page with a fake drone (recorded val_04 map, a person, camera, link): everything shown, and commands and keys arrive on the drone side unchanged.
- **Live check (val_04, driven through the page's websocket like an operator):**
  - Try 1 was cut short: the command center server was restarted during "go home", and stopping the server stops the whole stack (by design). Two small things seen: after the keys were let go the drone coasted ~0.6 m (it held "where it is now" every step, so it never braked to a point): now it holds the spot where the keys were let go; and a harmless double ROS shutdown at exit.
  - **Try 2: PASS.** Stack up in 27 s; take off 18 s; teleop forward flew it in through the front door, turn, sideways, up, back all as asked; hold; **go home: 10 m back along its own path in 45 s, landed 8 cm from the start mark**; **search floor 0: 44 steps, 8 turns, 650 s, back at the start, landed** (battery 81%); map of floor 0 on the page (340 m2); no warnings. No people found: correct, val_04 has nobody on the ground floor.
  - The test script sends no "keys let go" message (the page does, on key-up), so in the test the drone stopped only after the 0.6 s timeout, radio delay and braking.
- **Battery and resume:** the simulated battery lasts 25 flight minutes and the drone flies home by itself at 15%; a whole-building search of val_00 needs about 34 (65 look spots). New command **resume** (and a Resume button): after a battery swap the drone flies the part already searched again without turning, then searches the rest.
- **Live run, val_00 whole-building search through the command center (run 1):** 215 of 418 steps (floors 0-2) when the battery reached 15%; the drone then **flew 73 m home along its own path, down two flights of stairs, and landed 0.33 m from the start mark with 8% left**. People on the floors searched: 4 of 5 found, median error 0.20 m (P1 crouching 0.03 m, P7 sitting 0.30 m, P4 lying 0.80 m, P3 sitting 0.10 m), the lying P2 missed, and 1 false person (P1 seen over the table, placed 1.8 m off: the reason for the "top" locate rule). One stall: the drone stood still for ~3 minutes at step 215 (floor 2) with the battery not dropping, so the simulated clock had slowed or stopped; not yet explained.
- **Blank page:** the operator's first page showed nothing (not even the building list): it was not connected. Open exactly http://localhost:8080 in Chrome or Firefox (not an editor preview, not the html file), reload with Ctrl+Shift+R.
- **The "standstill" was a radio dead zone, not the drone (found in run 2):** in both val_00 runs the page froze for minutes at (15.0, 8-9) on floor 2. Both times it was door D037 into room F2-09 (step 215 of run 1, step 66 of run 2). The onboard logs show the drone flew on normally the whole time. The link model gives that room 3 walls + the outer wall + 1 floor to the antenna: SNR 1.6 dB, 95% of messages lost. The same happened in parts of floors 3 and 4 and in the far stairwell. **Fix (page only):** after 3 s without news the mode badge says "no news N s (weak link)" in orange, a new "last heard" row shows how old the numbers are, and the drone arrow turns grey (last known place). Reload the page to get it.
- **Battery did not drain on stairs or while taking off** (it only counted above 0.4 m): now it drains whenever the motors are on.
- **Per-run files:** the tracker writes `runs/person/BUILDING_gcs_MMDD_HHMM.json` and the stack logs go to `gcs/logs/BUILDING_MMDD_HHMM/`, so a new run no longer overwrites the last one (needs a server restart).
- **Live run 2, val_00, "search floors 2, 3 and 4":** 270 steps, 38 look spots. Battery 15% on floor 4 after room F4-06 (step 228): flew 86 m home along its own path down three stairwells, **landed with 9%**, 0.5 m from the start mark (the floor 4 drift, below). Result: P3 0.23 m, P5 0.20 m, P0 0.47 m (lying), P6 (lying, floor 4) missed: it was in the part not searched or not seen. One false person on floor 0 (at 20.5, 6.2, 25 views), a floor the run only crossed.
- **The "top" rule broke lying people:** with "top", P0 (lying) split into a 4-view track 0.73 m off plus a false person 1 m away; a lying person's box is wide and short, so its top half is mostly background. **Fix: "upright" (new default)** uses the top 55% only when the box is taller than wide. Run 2 again with `--relocate upright`: P0 0.47 m, 36 views, no false person on floor 4; the made-up occlusion test keeps every "top" fix (crouching behind a table 1.28 m -> 0.08 m).
- **val_00, both runs together (run 1 for floors 0-1, run 2 for floors 2-4): 6 of 8 people found, median error 0.27 m (gate 0.5 m: PASS).** Missed: P2 and P6, both lying and partly hidden.
- **Drift on floor 4:** sideways error with loop closure reached 0.33-0.46 m on floor 4 (gate 0.3 m per floor). Floors 0-3 stayed mostly under 0.3 m. Still open.
- **Cramped page (operator feedback):** the People found list was squeezed to one row by the fixed grid. **Fix:** the page is now a board of six panels; "Edit layout" lets the operator drag panels by the title bar, resize them from the corner, hide (x) and show them again; the layout is kept in the browser (localStorage), "Reset layout" restores the default (`gcs/static/layout.js`, DEFAULT at the top). Checked in headless Chrome: drag, resize and reload keep the layout.

### 41. Floor 4 drift: the heading turns 1.5 deg on the way up, and loop closure cannot see it
- **Problem:** in the live val_00 search (run 2) the sideways error reached 0.40 m on floor 2, 0.46 m on floor 3 and 0.50 m on floor 4 (gate 0.3 m), then fell back to about 0.05 m each time without a big loop correction.
- **Cause, found from the poses saved with every person box:** the heading was about **1.5 deg off** on floors 2-4 (0 deg back on floor 0). A heading error turns the whole position around the place where it happened: 1.5 deg at 15 m = 0.39 m. That is why the error grew going away from the stairs and shrank coming back. Loop closure only compares places on the same floor that were seen before, so on the first visit to a floor nothing fixes the heading.
- **Fix (`loop_closure.py`, step 5, "wall heading"):** indoor walls run in two directions at right angles. Each keyframe measures which way its walls run (surface directions of the upright points, folded every 90 deg); the first keyframe gives the reference. If later walls look turned, the heading has drifted by that much: each keyframe gets an extra string in the pose graph pulling its heading back (trust 0.5 deg; mismatches over 6 deg ignored, they are not drift). No building plan, no true position: the only assumption is square walls (the usual "Manhattan world" assumption indoors). Switch: `WALL_HEADING`.
- **Test 1, the five recordings as they are** (`replay_node.py`; their heading never drifted more than 0.6-0.8 deg): nothing got worse, some better. Worst sideways val_01 0.18 -> 0.11, val_03 0.17 -> 0.14, val_04 0.18 -> 0.16, val_00 0.28 -> 0.27, val_02 0.12 -> 0.09 m.
- **Test 2, a 1.5 deg heading drift added** (new `replay_node.py --turn 1.5`, path and scans turned together like a real drift): worst sideways val_01 0.44 -> **0.11 m**, val_04 0.44 -> **0.16 m**, val_00 0.28 -> 0.27 m (its loops already caught it); worst floor val_01 0.23 -> 0.11, val_04 0.25 -> 0.08 m. With the fix the numbers are the same as with no drift added.
- **Speed:** the pose graph is now solved after each keyframe whose walls disagree by more than 0.2 deg: 17 ms with 400 keyframes, 115 ms with 3000.
- **Live test, val_00 "search floors 2, 3 and 4" (run 3), 2026-12-23: PASS on every floor.** Worst sideways error with the fix: floor 0 0.08, floor 1 0.08, **floor 2 0.11 (run 2: 0.40), floor 3 0.12 (0.46), floor 4 0.16 m (0.50)**; typical 0.04-0.07 m. FAST-LIO2 alone still slid up to 0.56 m on floor 4; the correction removes it. No "own position is wrong" warnings (run 2 had several at 0.5 m). People: P3 0.21, P5 0.06 (was 0.20), P0 0.48 m, no false person (run 2 had one).
- **First try did not start:** the laptop had gone to sleep; after waking up CUDA was broken for every program ("Failed to create stream on device cuda:0", PyTorch "CUDA unknown error"). Fix: close QGroundControl (it held `/dev/nvidia-uvm`), then `sudo rmmod nvidia_uvm; sudo modprobe nvidia_uvm` (or restart). Turn automatic suspend off for long runs.
- **Battery too tight:** run 3 landed with **3%**: going home from floor 4 (86 m, down the stairs) took 12%, and the rule was a fixed 15%. **Fix (`commander.py`):** every 10 simulated seconds the commander works out its way home (the same loop-cut path go-home flies) and the battery that needs (at 0.4 m/s, plus 5% for landing); it goes home at that level, or at 15% if that is more. The path is now worked out with numpy: same route as before, 7 ms instead of 0.7 s for a 4000-point flight (checked on a made-up flight). For run 3 it would have turned back at about 19% and landed with about 7%.

### 42. val_01: the drone fell over right after take-off (the flying loop stopped for 7.5 s)
- **Problem:** first val_01 whole-building search: take-off fine, then at 1.1 m the drone dropped, landed hard and tipped over ("Attitude failure (roll)"). FAST-LIO2 then went kilometres off (a lidar lying on the ground), so go-home asked for 73 km.
- **Cause (PX4 flight log):** "Failsafe activated: switching to Position mode" 7 s after take-off. The commander planned the search tour *inside the flying loop*, after take-off. A whole-building plan takes 4.7-7.6 s (val_00 4.7, val_04 7.3, val_01 7.5); with no setpoints for 0.5 s PX4 leaves offboard, Position mode needs a hand controller we do not have, so it came down. Earlier runs got away with it: part searches plan faster, or planning happened on the ground.
- **Fix (`commander.py`):** `in_background()`: slow jobs run in a thread while the loop keeps sending "stay here" setpoints. The search is now planned first (on the ground), then the drone takes off. Check: during the 7.5 s val_01 plan the longest gap between setpoints was 11 ms (PX4 limit 500 ms). Second try took off and searched normally.
- **Also fixed:** my run script waited for the commander's "ready" event, which can be lost (sent 2 s after the radio relay started, before it was connected); it now waits for live status messages.

### 43. Phase 4 started: SmolVLA does not train on a 4 GB GPU
- **Correction:** earlier advice said SmolVLA fits the laptop. LeRobot's hardware guide gives about 10-16 GB for SmolVLA fine-tuning (vision encoder frozen, small batch). Training has to run elsewhere (university GPU, Kaggle/Colab 16 GB T4, or rented); the laptop collects data and runs the model.
- **Done:** `phase4/demo_recorder.py`: one episode per command (front camera 320x180, nose-up map crop 128x128 with the episode's path, 7-number state, 4-number action = what PX4 would fly from the commander's target, the command text), 10 frames per simulated second. The commander now publishes `/drone/setpoint` for it. Offline check with made-up messages: flying north nose-north gives forward 0.6 m/s (0.5 feed-forward + 1.0 x 0.1 m lag); a wall north of the drone is at the top of the crop with the nose north and on the left with the nose east; 4 s -> 40 frames, videos readable. Plan in `phase4/README.md`.

### 44. val_01 live person search (open-plan building): 8 of 9 found, median 0.17 m
- **Run 1, "search the building"** (after the #42 fix): 307 steps, 47 look spots. Battery rule (#41): turned back on floor 3 at **23%** (the 111 m way home needed 24% with the spare), landed with **9%**. **"resume" worked live** for the first time: took off again and flew back to step 190. The second battery ran out on floor 4 (turned back at 25% for 124 m, landed with 10%) at step 253 of 306. Drift: worst 0.12 / 0.14 / 0.16 / 0.17 / 0.20 m on floors 0-4 (gate 0.3 m).
- **Run 2, "scan the 4th floor for people"** on a fresh stack with the new commander code (plan before take-off, new phrasings): 110 steps, no failsafe; all 5 people of floor 4 found, including the two lying ones run 1 never reached (P3 0.13 m, P5 0.20 m).
- **Together (run 1 floors 0-3, run 2 floor 4): 8 of 9, median error 0.17 m. PASS.** Missed: P7 (crouching, partly hidden, floor 1). False: 3 (one on floor 3; two on floor 4 are second tracks 0.7 and 1.1 m from P1 and P3). P6 (sitting) was 0.73-0.77 m off in both runs, also with the true position: placing a seated person next to furniture, still open.
- **Resume was slow:** it flew all 189 finished steps again, rooms included (475 m), which used about 45% of the second battery. **Fix (`commander.py` `shortcut()`):** a room visit goes in and out through the same door, a loop; on resume loops are cut like go-home does. Back to step 190 in val_01: 154 m instead of 475 m (val_00 to step 228: 88 instead of 479 m; val_04 to step 150: 124 instead of 345 m). Every cut move is under 0.6 m; the long legs are the original tour's. Not flown live yet.
- **Word reader:** more phrasings for the demos: check / sweep / scan / inspect, "2nd floor", "fly back to the start and land" = go home, "come back and land" = go home (was: land on the spot). 25 test sentences right, and all 40 phrasings `phase4/run_demos.py` can say.

### 45. First live demo recording (train_00, floors 0 and 1): works, but the expert flies in a way that is bad to learn from
- **Run:** `python3 run_demos.py train_00 --floors 0 1`, 35 min of real time. 4 commands, no errors, no failsafes. Saved: "search level 0" (3683 frames, 6.1 sim min) and "search floor 1" (5090 frames, 8.5 sim min, climbs to floor 1 at z 4.6 m and back). 38 MB in total. Videos and data have the same frame count, 10 frames per sim second.
- **Problem 1, the drone only ever turns left:** the turn action was never negative. Not a recorder bug: the heading turned 3960 deg in floor 0 = 11 look spots x one full left turn. Between look spots the commander keeps the heading fixed, so the drone flies sideways and backwards, and the front camera often does not see where it goes. A VLA would learn to fly blind. **Fix to do:** face the direction of travel on each move (turn first, then fly), and turn the look spins either way.
- **Problem 2, "go home" episodes are empty:** every search already ends back at the entrance (floor 1's search flies up the stairs and back down). The home commands were 14 frames (kept) and 6 frames (dropped): just a landing. **Fix to do:** in `run_demos.py`, say "go home" in the middle of a search (stopping it at a random step), so the home episode has a real flight.
- Warning "own position is 0.52 m wrong" once, during the landing at the entrance. Not looked at yet.
- **Fix 1 (`commander.py`):** `face()` turns on the spot at 0.8 rad/s until the real heading is within 0.1 rad; `line()` (the tour) calls it before every move longer than 0.5 m and holds that heading while flying (not for the small door-centring slides). Going home and exploring look 1 m ahead along the path (`ahead()`), turning on the spot first when that is more than 0.8 rad away. Look spins go left or right at random. Offline check with a lagging heading: 90 deg in 2.0 s, -162 deg turned the short way in 3.5 s, ending within 5 deg. Cost: about 1-4 s per turn. Not flown live yet.
- **Fix 2 (`run_demos.py --interrupt 0.5`):** half the searches are called home after a random room (1 to all-but-one) plus 5-40 s, so the home episode is a real flight; then "resume" (5 phrasings, all read as resume), which also tests the resume shortcut (#44) live; then "land". The interrupted search is saved as "interrupted by a new command".

### 46. Training SmolVLA: the laptop can, Kaggle is used (my 10-16 GB estimate was wrong)
- **Setup:** LeRobot 0.7.1 needs Python 3.12 (the laptop's ROS Python is 3.10): separate environment `~/lerobot_env` made with uv, `lerobot[smolvla,dataset,training]` (the smolvla extra alone has no video reader `av`).
- **Converter `phase4/to_lerobot.py`:** demos/ -> LeRobot dataset (front 320x180 and map 128x128 as videos, state 7, action 4, task = the words). train_00: 3 episodes, 8787 frames, 26 MB, 53 s. Read back: state and action equal the recording, frame 1500 the same picture.
- **Laptop test (RTX 3050 4 GB):** batch 1 = 1.66 GB; batch 8 = 2.9 GB, 0.6 s/step, 13 samples/s, loss 1.6 -> 0.93 in 30 steps; batch 16 out of memory. Why it fits: smolvla_base keeps 16 of the VLM's layers, freezes it (bf16), and trains only the 100M-parameter action expert. I had said 10-16 GB from LeRobot's hardware guide.
- **Still Kaggle:** Isaac needs the same 4 GB while recording demos, and a full run (20k steps x batch 64) would take about a day on the laptop.
- **fp16 mixed precision fails:** `_amp_foreach_non_finite_check_and_unscale_cuda not implemented for BFloat16` (the VLM is bf16, the fp16 loss scaler cannot unscale it). So `--accelerator.mixed_precision` stays "no". `--policy.use_amp` does nothing in training.
- **Kaggle notebook `phase4/kaggle_train_smolvla.ipynb`** (made by `make_kaggle_notebook.py`): Python 3.12 env in /tmp, torch from the CUDA 12.8 index when the driver is older than 580 (default torch 2.15 is built for CUDA 13.2), finds the dataset (or unzips it), trains, keeps the last two checkpoints (1.3 GB each). Kaggle API: the new "API Tokens" go in `~/.kaggle/access_token` (kaggle CLI 2.x), not kaggle.json.
- **Kaggle runs:** install problems first: `uv venv` asked "replace it? [y/n]" and waited forever (fix `--clear`); `VIRTUAL_ENV=/tmp/env uv pip install` put nothing in the env (fix `--python /tmp/env/bin/python`). Driver 580, torch 2.15 cu132, Tesla T4.
- **Test run 200 steps, batch 32: 9.3 s/step, 3.4 samples/s, 7.6 GB** (loss 0.55 -> 0.52): 4x slower than the laptop. Not the data (data_s 0.002): the T4 (Turing) has no bf16 hardware and smolvla_base loads its VLM in bf16. 20k steps would be ~52 h, more than Kaggle's 30 h a week.
- **Fix:** load the VLM in fp32 (`sed` on `smolvlm_with_expert.py` after the install, `torch_dtype="float32"`) and train with `--accelerator.mixed_precision=fp16` (now all weights are fp32, so the fp16 loss scaler works). **1.8 s/step, 18 samples/s, 8.9 GB**, loss 1.48 -> 0.84 in 40 steps, no nan. 20k steps x 32 looked like about 10 h. Could not test on the laptop (fp32 does not fit next to another program on the 4 GB GPU).
- **New notebook, run from top to bottom (200 steps): works.** 7 min 29 s = 2.25 s/step on average, start-up and checkpoint saving included. At that rate 20k steps = 12.5 h, over Kaggle's 12 h session limit, so the real run is set to 15000 steps (about 9.5 h). Checkpoints are 2.5 GB each in fp32 (were 1.3 GB in bf16): five = 12.5 GB of the 20 GB output limit.
- **My GPU test crashed another program:** the fp32 test (12:18:16-12:18:56 on 2026-12-23) filled the 4 GB GPU while the user's `train_ppo.py` (another project) was running; it died at 12:18:54 with "Failed to allocate". It had saved a checkpoint and was resumed. Rule: look at `nvidia-smi` for other programs before anything that uses the GPU, and wait for them.

### 47. Second train_00 recording: fixes of #45 confirmed live; frame timing wrong; swinging after repeated take-offs
- **Run (2026-12-23, 13:32-14:35):** floor 0 search, floor 1 called home after room 7 of 14, "carry on searching", land. No errors, no failsafes, stairs fine in both directions. Four commands from the web page cut the first search after 0.9 min; it was resumed.
- **Camera facing (#45 fix 1) works:** while moving, camera within 30 deg of the flight direction: floor 0 25% -> 100%, sideways or backwards 68% -> 0%; turns left and right. Floor 1 parts: 89-93% (the rest is the swinging below and short settling).
- **Go home (#45 fix 2) works:** "return home" flew 38.9 m from floor 1 to the entrance in 71 sim s (was 14 frames).
- **Resume shortcut (#44) works live:** 57 m to the first new room (the first part, rooms included, was 126 m); all 14 look spots done, none twice. Battery 100 -> 63%.
- **Position:** worst 0.29 m (floor 0) and 0.31 m (floor 1, 4 of 1595 readings over 0.30), median 0.08 / 0.13 m.
- **Frame timing was wrong:** the recorder saved a frame every 0.12 s, not 0.10 (setpoints come every 0.06 s, and it waited for "0.1 s after the last frame"), so 8 a second in a dataset marked 10. **Fix:** `to_lerobot.py` puts every episode on an even 0.1 s grid from the saved times (also fills missed frames) and skips episodes under 10 s; `demo_recorder.py` keeps a grid (tested offline only). Dataset now: 5 episodes, 15496 frames, 25.8 min.
- **Landings are not recorded:** PX4 lands by itself, the commander sends no setpoints. "land" never makes an episode.
- **OPEN, swinging after repeated take-offs at the entrance:** sideways swing in the first 10 s after lift-off: 0.12 m (1st take-off), 0.68 m (2nd), 1.20 m (3rd, about 4.5 s per swing, 40 s to die out). One run only, so "grows with each take-off" is not proven. Same place and look as #32 (flat front wall, position estimate slides along it, one take-off failed there). The home + resume pattern of `run_demos.py` needs several take-offs there.

### 48. test_00, floor 2: the "stop" was the simulator window being closed; position 0.39 m off (drift still open)
- **Run (2026-12-23, 14:52, started from the web page):** "search floor 2". After 6 looks in 4 rooms: "searching stopped: more than 1 m off the planned line. Holding."
- **Looked wrong, was not:** the true path shows the drone cruising normally down the corridor at 1.3 m/s until the last simulated step. The simulator log says "Simulation App Shutting Down" at the same second (15:09:00), a normal shutdown, no crash. The commander's message came 0.2 s after the last step, so the most likely cause is the position jumping while the simulator closed. Lesson: do not close the Isaac window during a flight; use Stop on the web page.
- **Still open, the drift is real:** sideways error (with loops) worst 0.13 m on floor 0, 0.15 m on floor 1, **0.39 m on floor 2, over 0.30 in 145 of 204 readings** (gate 0.3 m). It grew from 0.15 to 0.37 m within 40 simulated s (t 258-294 s) and then stayed. Not looked into yet. The pilot recording uses floors 0 and 1 only. Logs: `phase3/gcs/logs/test_00_1223_1451/`.
- **Careful:** test_00 is a test building. Do not tune anything on it; reproduce the drift on a training building.

### 49. Pilot recording: one take-off per flight
- **Why:** the swinging after repeated take-offs (#47).
- **Change (`phase4/run_demos.py`):** one flight = one floor, with a fresh simulator. Home partway in half the flights, no "resume" any more, so the VLA gets no "resume" examples. A failed flight is tried once more; finished flights are listed in `demos/flights.jsonl` and skipped after a restart; it waits while another program uses the GPU.
- **Checked** with a pretend command center (failure, retry, skip). Live pilot started 2026-12-23, 17:41: train_00 to train_09, floors 0 and 1, seed 3 (20 flights, 10 called home partway).

### 50. The VLA pilot program: late answers made the (pretend) drone spiral away
- **Written (`phase4/`):** `vla_server.py` (the model, Python 3.12), `vla_commander.py` (the commander with the VLA as pilot, ROS), `check_vla.py` (model against expert on recordings). The pictures and state come from the recorder's own code, so the VLA sees in flight what it saw in training.
- **Problem, found in a test without simulator (pretend drone, pretend model):** one answer holds 5 s of speeds in the drone's own frame. With answers 2.5 simulated s late, these speeds were flown from another place and another heading than they were meant for: the drone ended 45 m away.
- **Fix:** each answer is made into a path in the building, starting at the position and heading when the picture was taken. The drone follows that path by the clock (speed along it + 1.0/s x distance to it). Now it comes back and finishes with answers 0.5, 1.3, 2.5 and 3.4 s late.
- **Limit:** answers later than 2.5 s (half a plan) leave gaps in which the drone waits.
- **Also checked:** stops 0.40 m from a wall when the model flies straight at it (propeller tips at 0.373 m); gives up when the model does nothing for 40 s or answers with invalid numbers.
- **Not tested yet:** the real model's speed and memory beside the simulator (1.4 GB of GPU memory is free, so it may have to run on the processor), and any real flight. Both wait until the pilot recording is done, so that it is not disturbed.

### 51. "is anybody hurt on floor 1?" was not understood
- **Two parts:** the commander's word check only knew words like search, find and check; and the VLA would have seen only about 10 kinds of sentence in training.
- **Fix 1 (`phase3/commander.py`, `understand()`):** words like anybody, person, hurt, empty or who now mean a search, but only when a floor or the building is named. Without that, "who are you?" would have searched the whole building. Checked with 23 commands and all sentences of the running recording.
- **Fix 2 (`phase4/phrases.txt`, `phrases.py`, `to_lerobot.py`):** the operator's own sentences go into a list, and the converter gives every 5 s of a flight another sentence from it. No new flights needed: a search of floor 1 is the right example for every way to ask for it. `python3 phrases.py` checks the list.
- **Not known yet:** how well the trained VLA handles sentences outside the list.

---

### 52. Pilot recording finished: 20 of 20 flights, dataset checked (2026-12-23, 17:41 to 22:17)

- **Result:** all 20 flights worked on the first try. 68,580 recorded frames, 120.7 simulated minutes; 10 full searches (every planned look done), 10 called home partway, 11 flights home. 9.2 to 9.9 frames per second. The camera faces the flight direction 98 to 100% of the time in searches and 83 to 100% on the way home.
- **Position error:** under 0.30 m in 19 flights. train_07 floor 0 reached 0.39 m, over 0.30 m only during the landing, which is not recorded, so it is not in the training data.
- **Dataset:** 30 episodes (one 1-second "go home" left out), 72,413 frames at 10 fps, 94 different sentences. About 6,000 frames (8%) are "go home".
- **Check:** every row was compared with the recordings. 2,447 rows first looked different; all of them are exact ties (two recorded frames equally close in time). No wrong rows, no broken numbers.
- **Next:** 15,000 training steps on Kaggle (about 9.5 h at 2.25 s per step).

### 53. First real training (pilot, 15,000 steps on Kaggle, 2026-12-23 23:29 to 2026-12-24 about 08:05)

- **Result:** finished without errors, about 2.06 s per step. Loss 1.264 at step 50, 0.533 at 1,000, 0.298 at 5,000, 0.171 at 10,000, about 0.14 at the end. This is the loss on the training data only; it does not show how well the model flies.
- **Problem on the way:** the training was first started inside the notebook editor (Run All), which can stop when the browser is closed. **Solution:** Save Version, then Save & Run All (Commit). It has to appear as "Version #1 ... Running" under Active Events; the editor session is stopped with the power button.
- **Model:** `phase4/models/smolvla_pilot_15000/` (1.8 GB, not in git).

### 54. The model needed 1.9 GB on the GPU, the simulator leaves only about 1.4 GB

- **Measured:** 0.15 s per answer on the GPU, 2.9 s on the processor (without the simulator running; too slow, see issue 50).
- **Cause:** the model was loaded straight onto the GPU in full precision (1.8 GB) and then made smaller, but the program kept the memory.
- **Solution:** load it in normal memory first, make it smaller, then move it to the GPU, and leave out the part that writes words (not used here). `vla_server.py` now takes about 1.0 GB. The answers are exactly the same (largest difference 0.0 on 12 moments).
- **In flight:** both ran together for 8 simulated minutes, 0.26 s per answer, about 300 MB left on the card.

### 55. First VLA flight (val_00, floor 0): the same office four times

- **Result (2026-12-24):** stopped by the operator after 450 simulated s. It entered 1 of the 9 rooms (F0-06, four times) and the stairwell, and did not come back by itself. Not passed (rule: 80% of the rooms). It did fly the corridor and go in and out of doors by itself, in a building it had never seen. The safety filter changed its speed in 52% of the steps.
- **Cause:** the model answers from one moment only, it has no memory. Its only hint was the path on the map picture, and that showed just the last 60 s. It also went back in after 30 s, so it had not learned what the path means either (20 flights).
- **Offline check on an unseen building (90 moments of val_00):** it flies forward when the expert does (92%), but turned the same way as the expert in only 41% of the look-arounds. That score is unfair: in 150 recorded looks the expert turned left 87 times and right 62 times, depending on the next room, which the VLA cannot see.
- **Solution:** `map_marks.py` draws on the map picture what the camera has already seen (green, 87 degrees wide, up to 5 m, not through walls) and the whole path since take-off (blue). In a look-around the green grows with the turn. It is added to the recorded videos when the dataset is made, so the 20 flights can be used again. The live pilot uses the same code; a test gave identical pictures.
- **Also fixed:** `run_demos.py` refuses to record demonstrations while the VLA is the pilot, and refuses validation buildings in the training folder.
- **Too low over a chair:** the VLA sank to 1.03 m (the expert flies at 1.25 m) and passed 0.22 m beside the middle of a chair whose back is 0.94 m high. The legs of the drone may have touched it; the recording cannot show that. The lowest height the VLA may fly was 0.6 m, now 1.15 m.
- **Not proven yet:** that the marks help. That needs a new training and the same flight again.

### 56. "turn left", "turn right", "rotate 360"; and the look-arounds turned a random way

- **Wish:** give the drone simple turning commands. **Solution:** the commander understands turn left / right (90 degrees, or the number given), turn around (180) and rotate / spin / look around (360), turns on the spot at 0.8 rad/s, measures the real heading and then holds. Works with both pilots; after a turn the normal search goes on with "resume", a VLA search by saying the sentence again.
- **Why the commander and not the VLA:** the VLA answers from one moment and has no memory of where a turn began, so it cannot count 90 or 360 degrees. The commander measures it.
- **Tested:** 22 turn sentences right, 108 other sentences read as before, turns with a pretend drone within 2 degrees. First live turns (val_00, 2026-12-24, flown by the user with the VLA command center): "turn right" measured 89 degrees, "rotate 360" measured 359.
- **Problem in the live test:** every turn also showed "turn failed: object of type 'int' has no len()". The turn had already started; the crash was in writing the reply, which counted the floors of a search for every command, and a turn has a number there, not a list. My offline test had checked the sentence and the turning, but not the step between them. **Solution:** the reply counts floors only for a search. All 18 kinds of command now run through that step without an error. Confirmed live the same day: "turn right 60" and "turn left 60" measured 59 degrees each, no error.
- **Command center:** at the user's wish all flying buttons and the mode list are gone, everything is typed. Typing "teleop" still gives keyboard control and shows the keys.
- **Second recording interrupted twice:** stopped after flight 4 of 20 for the user's own test (12:29). At 13:46 the lid was closed while the battery was low; the laptop slept and lost power. No recording was lost. **Solution:** continued at 18:45 from flight 5 (finished flights are skipped); laptop plugged in, lid open.
- **Found on the way:** the look-arounds turned left or right **at random** (my own fix in #45, against a drone that only ever turned left). The "depending on the next room" in #55 was wrong. A random side cannot be learned. **Solution:** look-arounds always turn left. Used from the second flight of the second recording on (train_10 to train_19, started 2026-12-24 11:23); the 20 pilot flights and the first new one still have random sides.

### 57. Training data for all five floors

- **Wish (2026-12-24):** the VLA must learn every floor, not only 0 and 1. The recordings so far use floors 0 and 1 because of the position drift seen on higher floors (#48) and the flight time.
- **Decision:** 30 more flights, 10 each for floors 2, 3 and 4, spread over all 20 buildings (each building one or two of them), queued behind the running recording. `run_demos.py` now takes `train_00:2` for one chosen floor in a building. Expected 19 to 24 real minutes per flight: a floor more costs about 3 minutes (floor 0 took 12.8 on average, floor 1 15.7).
- **Training waits for them:** the Kaggle hours left this week are enough for one long training only, so it is better to train once, with every floor in it.
- **VLA flights:** the time limit of a search went from 15 to 22 simulated minutes, because floor 4 has four stairs up and four down. The simulated battery lasts 25, and its own rule flies home in time.
- **To check after the recording:** position error per flight (gate 0.3 m; flights above it are looked at before they are used), above all on floors 2 to 4.

### 58. The laptop froze or died four times in one evening: the USB disk loses its connection

- **Problem (2026-12-24):** sudden stop at 22:28, freeze at 22:43 (switched off with the power button), 49 s standstill at 22:50, sudden stop at 23:13. Each time without an error message at the end of the log. Always during train_18 floor 1, the flight that was up at the time.
- **First idea, probably wrong:** the 22:28 stop came seconds after the charger was unplugged, so we blamed the battery. But at 23:13 the log does not show the charger coming out, and the battery was full.
- **Cause (very likely):** the whole Ubuntu system runs from an external USB disk (Samsung T9). The kernel log shows the disk not answering for 39 s at 22:43 and 49 s at 22:50 ("uas_eh_abort_handler", USB reset, "I/O error"). When the disk stays away, everything stops and nothing can be written, not even an error. The same errors appeared on 2026-12-03 and 2026-12-21, only fewer. Pulling the charger may have moved the disk's cable. Not proven for 22:28 and 23:13, because nothing could be logged.
- **Damage:** 37 finished flights fine, all 59 finished recordings can be read. Two recordings of train_18 floor 1 were cut off and are useless (22:17 and 22:51).
- **Solution, programs:** `phase4/record_all.sh` holds the whole flight plan, skips finished flights, flies only with the charger in, and stops for good when the kernel log shows a new disk error. `to_lerobot.py` leaves out recordings that were cut off. Both tested with pretend faults.
- **Solution, hardware (open):** back up, then check the cable and the USB port; if the errors come back, another cable, then switching off the "UAS" mode for this disk.

### 59. The recorder gave up on a healthy flight: no radio for 15 minutes on floor 4

- **Problem (2026-12-25, 02:26):** the first search of train_05 floor 4 was ended with "search timed out" after 18 minutes. The drone was fine: 9 look-arounds done, position error 0.20 m, no error message.
- **Cause:** `run_demos.py` thought the drone was dead when it got no status for 900 real seconds. The status comes through the simulated radio, and on the upper floors the drone is out of reach for a long time. Worked out again from the recorded path with `building/comms.py`:

  | Flight | Longest time without radio (real time) |
  |---|---|
  | train_05 floor 4 | 917 s: failed |
  | train_02 floor 4 | 862 s: only just passed |
  | train_04 floor 3 | 772 s |
  | train_00 floor 2 | 305 s |

- **Solution:** "still alive" now means: the simulator still sends the true position (this does not go through the radio) and the commander program is still running. Limits: 300 s without a position, 90 minutes for a whole search (was 3 hours).
- **Test with a pretend command center:** radio silent for longer than the limit: old program fails, new program finishes the flight. Simulator dead and commander dead: both still noticed.
- **Result:** started again at 02:32; train_05 floor 4 went through on the next try (24.6 min), and the 20 flights up to 10:02 had no failure.

### 60. Dataset for all five floors, made before the recording was finished (2026-12-25)

- **Why early:** the upload had to start before 11:00, so a first version had the 65 flights finished by 10:02; the uploaded one has 67 flights and the first part of one more (train_14 floor 2), stopped at 11:00. Not flown yet: train_14 floor 2, train_16 floor 4, train_18 floor 4.
- **Checks of the 28 new flights:** picture counts match the rows in every recording; sideways position error at most 0.27 m (limit 0.30 m). The height was wrong for a short time in three flights: train_11 floor 4 (0.7 m for 17 s, floor 3 on the way), train_14 floor 4 (up to 0.65 m for about 10 s at the bottom), train_02 floor 4 (0.36 m for 5 s). Kept, because it is a very small part of the data. Not solved.
- **Left out:** the two cut-off tries of train_05 floor 4 (issue 59) and the two recordings cut off by the disk (issue 58).
- **Dataset (uploaded):** 104 episodes, 327,338 frames (9.1 h of flight), 229 different sentences, with map marks, 1.0 GB. Searches per floor 0 to 4: 21, 21, 10, 10, 8. Upper floors have fewer.
- **Upload:** two uploads of the same file ran at once and blocked each other; then the laptop changed its Wi-Fi and the upload hung without an error. Started again, the Kaggle tool goes on where it stopped. All 14 files on Kaggle have the same size as on the laptop.
- **Check of the finished dataset:** all rows compared with the recordings and one picture per episode: 0 wrong episodes; no sentence names another floor.

### 61. Second real training: all five floors, with map marks (17,000 steps on Kaggle, 2026-12-25 11:40 to about 21:15)

- **Training:** 2.0 s per step, 8.9 GB GPU memory, no error. Loss 1.31 at step 50, 0.23 at the end. Model: `phase4/models/smolvla_all_17000` (final step), training log beside it.
- **Check without the simulator** (recorded val_00 flight, floor 0, a building neither model was trained on; one flight only):

  | | Pilot model (20 flights, no marks) | New model (68 flights, marks) |
  |---|---|---|
  | Turns the same way as the expert (96 moments) | 52% | 73% |
  | Mean turn error, next 5 s | 0.375 rad/s | 0.279 rad/s |
  | Mean forward error, next 5 s | 0.234 m/s | 0.225 m/s |
  | Flies when the expert flies (55 moments) | 87% | 89% |

- **Still weak:** just carrying on with the present turn has a smaller turn error (0.202 rad/s) than the model.
- **Live flights the same evening (floor 0), not passed:**
  - val_00: 0 of 9 rooms in about 200 simulated s, with help from the operator (first model: 1 of 9). It hung for about 45 s in front of a glass wall (the camera sees the room behind it, not the glass; the safety filter held the drone 0.45 m away), flew past the real door of that office, then hovered in front of a plain wall 2 m before the next door.
  - val_04 (no glass inside on floor 0): 1 of 3 rooms, then it stood still in that office for 40 s and was stopped by the rule for that.
- **Likely cause:** the expert always knows the way, so the recordings hold almost no mistakes to learn from. In 9.1 h the drone faced an inside glass wall from under 1 m for only 10 s. The offline check looked better because there the expert was flying.
- **Decision (user, 2026-12-25):** no more work on the VLA. The planned pilot (`phase3/commander.py`) flies the searches.

### 62. Cleaning up the repository (2026-12-25)

- **Why:** the VLA was dropped, and logs, raw position tracks and results of recording flights had piled up (83 MB in 466 files on GitHub, 8.6 GB more on the laptop).
- **Moved out, not deleted:** everything went to `~/indoor_drone_removed/`, with the same folder names. That is `phase4/` (code, recordings, models), first tests of the simulator, raw tracks and logs, settings that were tried and not used.
- **Older entries in this file** still name files from `phase4/` and raw logs. The last commit that has them is `2ade14b`: `git show 2ade14b:phase4/README.md`.
- **Kept:** all scores (.json), pictures, and the five FAST-LIO2 tracks that the offline tests read.
- **Code:** `commander.py` no longer sends `/drone/setpoint` (only the demo recorder used it); `gcs/server.py` no longer has the `COMMANDER` option.
- **Changed on 2026-12-26:** the VLA code is back in `phase4/`, with both code links above: it should stay part of the repository. Checked: all programs load; not flown again. The planned pilot still flies the drone. Recordings and models (8.3 GB) stay in `~/indoor_drone_removed/phase4/`.

### 63. The person finder used twice the processor time it needed (2026-12-26)

- **Problem:** YOLO alone kept about 5 processor cores busy at 12.5 pictures a second, more than FAST-LIO2, the floor manager and the map together (1.5 cores, measured on the replayed val_00 flight).
- **Cause:** between two pictures its 8 threads did not sleep. They kept checking for new work ("spinning"), which counts as full load.
- **Solution (`person_finder.py`):** `OMP_WAIT_POLICY=PASSIVE` and `GOMP_SPINCOUNT=0`, set before torch loads, so the threads sleep while they wait.
- **Result:** 5.3 -> 2.2 cores, 41 -> 45 ms a picture, the same people found in the test picture.

### 64. First full flight after the clean-up, recorded for a video (val_01, "search floor 4", 2026-12-26)

- **Why:** the cleaned-up code (#62) and the new YOLO setting (#63) had not flown yet, and a video of a whole search was needed.
- **Result: PASS.** Take-off, four floors up the stairs, floor 4 searched, home and landed with 55% battery. The gap to walls and doors was not measured in this flight. All 5 people of floor 4 found, median error 0.18 m, worst 0.32 m. Own position worst 0.25 m on floor 4 (gate 0.3 m).
- **Still open:** one sitting person (P1) was counted twice, 1.1 m apart: first seen from 8.7 m through a doorway, then from inside the room.
- **Still open:** the warning "own position is 0.50 m wrong" came once during the landing, as in #45. Not looked at yet.
- **How the video was made:** the flight's data was recorded (camera, YOLO pictures, map, reports, true path), then the same path was drawn again in Isaac Sim in high quality. No screen recording, so nothing private can be in it. Files are in `~/linkedin_post/video/`, outside this repository.

### 65. The command center counted one person two or three times (2026-12-26)

- **Problem:** val_02, ground floor: the sitting person was reported as persons 1, 2 and 3, all within 1.1 m. In val_01 (#64) one person was also counted twice, 1.1 m apart.
- **Cause 1:** the drone does merge two reports that turn out to be one person, but the merged person could get the newer number and was then reported again as someone new. The command center was never told that a number had disappeared.
- **Solution 1:** the first number is kept (`person_finder.py`), the drone sends "number X is the same person as Y" (`person_node.py`), and the command center removes X (`gcs/server.py`, `app.js`).
- **Cause 2:** the first sighting from 8-9 m away can be more than 1 m off, so the merge distance was a little too small.
- **Solution 2:** `GATE` 1.0 -> 1.2 m, `MERGE` 0.8 -> 1.0 m. Real people on one floor stand at least 1.42 m apart in all 55 buildings, so nobody is joined with someone else.
- **Result on 7 saved flights (`score_people.py --retrack`):** 28 people found as before, false reports 7 -> 3, median error 0.20 m as before. The worst error went from 0.80 to 1.14 m (one person whose two reports are now one).

### 66. The drone touched a sitting person on floor 3 and never came home (val_02, 2026-12-26)

- **What was flown:** take off, "search ground floor", then "search floor 3", with a radio relay on floor 1. Recorded for the video.
- **Ground floor: good.** All 3 people found, back at the start mark after 6 minutes, own position error 0.02-0.08 m.
- **Floor 3: FAILED.** All 4 people were found (0.24-0.46 m off), but at 821 s, in room F3-05, the drone touched the sitting person P3 at the table. It tumbled and never came home.
- **Cause 1:** its own position was 0.28 m wrong. The error came during the stairs (0.24-0.31 m from then on), and loop closure and the wall heading did not remove it.
- **Cause 2:** the path planner does not know where people are, and the planned room search does not go through the safety filter, so nothing stopped it from flying that close.
- **Cause 3:** after the tumble FAST-LIO2 lost its position completely (thousands of metres wrong), and the commander kept trying "going home" with impossible path lengths. It does not notice that the position is lost.
- **Also seen:** the mission script carried on after the error and pressed "Land" on floor 3, and the simulator was not stopped afterwards.
- **Also seen:** 3 extra reports of people already counted before the contact, 1.2-1.7 m off, so just outside the new merge distance (#65).
- **Ideas for a fix, not started:** use the LiDAR distance (the safety filter) during the room search too, keep more distance from found people, make the error after the stairs smaller, and stop safely when the position is clearly lost.
- **Result: open.**

## Problems found in the plan itself

| Problem | What we decided |
|---|---|
| When the radio link is lost, the drone flies back to find it and can loop forever | Add a time limit for flying without a link |
| The VLA flies the drone during stair transit, but page 8 says the classical stack does | Not decided yet |
| The accuracy check is listed in Phase 2, but localization is only built in Phase 3 | Checked in Phase 3 |
| The target says 0.5 m "per person", the metric says "median" | Not decided yet |
| Merging sightings within 1 m joins two people standing close together | Not decided yet |
| No flight time is given for the battery budget | Not decided yet |
| No safety clearance is given; for a 0.9 m door it can be at most 0.3–0.45 m from the drone's centre | Not decided yet |
