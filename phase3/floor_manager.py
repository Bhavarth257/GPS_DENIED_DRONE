"""Floor manager: keeps track of which floor the drone is on and corrects FAST-LIO2's height with the downward rangefinder.

Why: FAST-LIO2's map slowly tilts (about 0.4 deg per stair climb), so its height is wrong far from the stairwell (issues_faced.md #21).
How:  ground = LIO height - rangefinder height  is the floor surface under the drone, as the (tilted) map sees it.
      On one floor the real floor is level, so the ground values form a tilted plane  ground = a + b*x + c*y.
      Fit that plane per floor (ignoring furniture and stairs, which jump away from it) and remove the tilt:
      height = LIO height - (b*x + c*y - (b*x0 + c*y0))  where (x0, y0) is where the drone arrived on the floor.
Floors: the drone has changed floor when the ground stays steady for 1.5 s at least 2.4 m above or below the current floor
      (stairs change the ground smoothly; landings are only half a floor up, so both are ruled out).
      If that floor was seen before (within 1.0 m; floors are 3.0-3.6 m apart) it is reused, otherwise a new floor starts.
Drift: FAST-LIO2's height can drift by 0.6 m or more over a climb and does not always come back (val_03).
      So all floors are stored in one frame fixed on their first visit, and  drift = LIO ground - stored floor  is kept:
      reset when the drone arrives on a known floor, and followed while it flies over a floor seen before.
      FAST-LIO2 can also snap back by 0.5 m in a few seconds when it re-locks onto an old part of its map (val_04, t=745 s).
      Telling that apart from furniture: furniture, a person or a stair edge makes the rangefinder JUMP between two readings;
      LIO drift moves the ground SMOOTHLY while the rangefinder stays steady. Smooth moves are followed, jumps are not.
Nothing here knows the building plan: only LIO, the rangefinder and time.

Offline test:  python3 floor_manager.py val_04 runs/val_04_B_lio.csv    -> runs/val_04_B_fm_lio.csv, scored by eval_lio.py
"""
import numpy as np

RANGE_POS_Z = -0.05          # rangefinder sits 5 cm below the body centre (phase1/sensors.py)
STEADY_S, STEADY_M = 1.5, 0.06
NEW_FLOOR_M = 2.4            # floors are 3.0-3.6 m apart; a stair landing (half way, 1.5-1.8 m) must not count as a floor change
KNOWN_FLOOR_M = 1.0          # after a floor change, a known floor this close to the expected height is the same floor
DRIFT_RATE = 0.02            # share of each on-floor reading used to follow the drift (10 Hz -> about 5 s to follow)
FOLLOW_RATE = 0.2            # same, when the ground moved off the floor smoothly (LIO snapping back): follow in about 0.5 s
JUMP_M = 0.10                # rangefinder change between two readings (0.1 s) that means an edge passed under the drone (noise is 1 cm)
OUTLIER_M = 0.12             # a reading further than this from the floor plane is furniture, stairs or a person
MIN_FIT, FIT_SPAN_M = 40, 3.0


class Floor:
    def __init__(self, ground, x, y):
        self.level, self.x0, self.y0 = ground, x, y        # level = ground height when the drone arrived
        self.pts = []                                      # (x, y, ground) samples that lie on the floor
        self.done = False                                  # True once the drone has left it: the plane is kept as it is
        self.b = self.c = 0.0

    def predict(self, x, y):
        return self.level + self.b * (x - self.x0) + self.c * (y - self.y0)

    def add(self, x, y, g):
        if self.done: return
        self.pts.append((x, y, g))
        if len(self.pts) >= MIN_FIT and len(self.pts) % 10 == 0: self._fit()

    def _fit(self):
        P = np.array(self.pts[-3000:]); dx, dy = P[:, 0] - self.x0, P[:, 1] - self.y0
        if max(np.ptp(dx), np.ptp(dy)) < FIT_SPAN_M: return     # too little ground covered to see a tilt
        A = np.column_stack([dx, dy]); r = P[:, 2] - self.level
        for _ in range(2):                                      # refit without the worst readings
            sol, *_ = np.linalg.lstsq(A, r, rcond=None); keep = np.abs(A @ sol - r) < 0.05
            if keep.sum() < MIN_FIT: break
            A, r = A[keep], r[keep]
        self.b, self.c = sol


class FloorManager:
    def __init__(self):
        self.floors, self.cur, self.recent = [], None, []
        self.drift = 0.0             # LIO ground minus stored floor height
        self.last_rng, self.off = None, False    # off: something is under the drone since the last on-floor reading

    def update(self, t, x, y, z, tilt_cos, rng):
        """One step. x, y, z: LIO position; tilt_cos: cos of the body's tilt from level; rng: rangefinder reading (m), or None.
        Returns (corrected height, floor index or None)."""
        ground = None
        if rng is not None and 0.05 < rng < 8: ground = z + RANGE_POS_Z - rng * tilt_cos
        jump = ground is not None and self.last_rng is not None and abs(rng - self.last_rng) > JUMP_M
        if ground is not None: self.last_rng = rng
        if ground is not None:
            self.recent.append((t, ground)); self.recent = [(a, g) for a, g in self.recent if a > t - STEADY_S]
            steady = self.recent[-1][0] - self.recent[0][0] > STEADY_S * 0.9 and np.ptp([g for _, g in self.recent]) < STEADY_M
            if steady: self._which_floor(np.median([g for _, g in self.recent]) - self.drift, x, y)
            f = self.floors[self.cur] if self.cur is not None else None
            if f is not None:
                e = ground - self.drift - f.predict(x, y)
                if abs(e) < OUTLIER_M:
                    self.off = False
                    if f.done: self.drift += DRIFT_RATE * e      # floor seen before: follow the drift
                    else: f.add(x, y, ground - self.drift)       # first visit: learn the floor's tilt
                elif jump: self.off = True                       # an edge passed below: furniture, a person or stairs
                elif not self.off and f.done: self.drift += FOLLOW_RATE * e   # moved smoothly with nothing below: LIO drift
        if self.cur is None: return z, None
        f = self.floors[self.cur]
        return z - self.drift - (f.predict(x, y) - f.level), self.cur

    def _which_floor(self, g, x, y):
        """g: steady ground with the current drift removed."""
        if self.cur is not None:
            step = g - self.floors[self.cur].predict(x, y)
            if abs(step) < NEW_FLOOR_M: return                   # same floor, a landing, or furniture
            self.floors[self.cur].done = True
        near = sorted((abs(g - f.predict(x, y)), i) for i, f in enumerate(self.floors) if not (i == self.cur))
        if near and near[0][0] < KNOWN_FLOOR_M:
            self.cur = near[0][1]; self.drift += g - self.floors[self.cur].predict(x, y)   # back on a known floor: reset the drift
        else:
            self.floors.append(Floor(g, x, y)); self.cur = len(self.floors) - 1
        self.off = False


if __name__ == "__main__":
    import os, sys
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Range
    from scipy.spatial.transform import Rotation as R
    D = os.path.dirname(os.path.abspath(__file__)); name, lio = sys.argv[1], sys.argv[2]
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=f"{D}/bags/{name}", storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/rangefinder/range"])); RG = []
    while r.has_next():
        _, data, _ = r.read_next(); m = deserialize_message(data, Range); RG.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.range))
    RG = np.array(RG); E = np.loadtxt(lio, delimiter=",", skiprows=1)
    fm, out, floors = FloorManager(), E.copy(), []
    for row in out:
        t = row[0]; i = np.searchsorted(RG[:, 0], t); rng = RG[i - 1, 1] if 0 < i and t - RG[i - 1, 0] < 0.05 else None
        up = R.from_quat(row[4:8]).apply([0, 0, 1.0])[2]
        row[3], k = fm.update(t, row[1], row[2], row[3], up, rng); floors.append(-1 if k is None else k)
    dst = lio.replace("_lio.csv", "_fm_lio.csv"); np.savetxt(dst, out, delimiter=",", header="t,x,y,z,qx,qy,qz,qw", comments="", fmt="%.5f")
    print(f"floors found: {len(fm.floors)}; floor visits in order:", [k for i, k in enumerate(floors) if i == 0 or k != floors[i - 1]])
    for i, f in enumerate(fm.floors): print(f"  floor {i}: level {f.level:+.2f} m, tilt removed {np.degrees(np.arctan(f.b)):+.2f} / {np.degrees(np.arctan(f.c)):+.2f} deg (x / y), {len(f.pts)} readings")
    print("corrected path:", dst)
