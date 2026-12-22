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

### 19. Long jobs stopped when the Claude session closed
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

### 34. Crash in the corridor building: the position slips along the corridor (open)
- **Test:** val_00 (corridor style), flying on our own position. The drone hit the frame of door D008 (1.00 m wide) after about 2 minutes. The test then ended itself. **This building fails.**
- **Cause:** the position had slipped 0.26 m along the corridor, so the drone aimed beside the door. Smooth corridor walls say little about how far along it the drone is. The recorded val_00 flight had the same slip (0.2 m in the first minute), but there the pilot steered by the true position, so nothing happened.
- **Why loop closure does not help:** on the first way through a corridor there is no older scan to compare with.
- **Tried:** FAST-LIO2 was told our motion sensor is far noisier than it is (gyroscope variance 0.1; the real one is about 0.00003). With values close to the real noise (`acc_cov 0.004`, `gyr_cov 0.0001`), the worst slip in the first 89 s of the recording went from 0.17 to 0.10 m. Better, not solved, and only one run each, so the settings are **not changed yet**.
- **Next:** (1) test these settings on all five recordings, (2) let the drone find the door opening with its LiDAR and fly through its middle, so that a position error of 10-25 cm no longer matters.

---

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
