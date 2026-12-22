"""The drone's map of what it has seen, floor by floor: walls and furniture (occupied), seen-empty space (free), and unknown.

The plan asks for nvblox (a GPU map) "or Voxblox/OctoMap as fallback". Our 4 GB GPU is already full with Isaac Sim, so this is the
fallback idea written small: a CPU grid of 10 cm cubes for each floor, in the height band the drone flies through
(8 layers of 10 cm, 0.9-1.7 m above the floor). A 2D map is not enough: rays pass under a stair step or over a cabinet,
and one height cannot say "free below 1.49 m, solid above".
Who uses it:  safety filter  -> clearance(): how far is the nearest wall from this point?
              frontier exploration -> frontiers(): where does known free space meet unknown space? (= where to look next)
              GCS screen -> picture of the map

How a LiDAR scan goes into the map (add()):
  occupied  a point hit something 0.9-1.7 m above the floor: the height the drone's body sweeps at its flight height of 1.25 m,
            plus 10-15 cm. Lower things (tables, beds) are not in this map: the drone flies over them. Floor and ceiling hits are not walls.
  free      a LiDAR ray passed through the cell while it was in that height band. Why not 0.3-2.0 m: the LiDAR sits at 1.38 m and
            looks over a table, so its rays would mark the table's cells free while the table itself is in the band (rays to the ceiling and floor count for the part
            of their way that is in the band)
  A cell is occupied once it was hit in at least two scans, however many rays passed through it. Rays pass under a stair step or
  over a 1.05 m cabinet inside the band, and would outvote the hits: the map would then say "free" where the drone's top hits the step.
  (Fine here: people and furniture do not move. Something that moves would need the passes to clear it again.)

Offline check on a recorded flight (no simulator, about a minute):  python3 mapper.py val_04 [--pose truth|lio]
  or check a map saved during a live flight:  python3 mapper.py val_04 --load map.npz
  Builds the map from the recorded scans and compares it with the real building: are the walls where the map says,
  is anything marked free that is really solid (dangerous), and how much of the building was seen. Picture: runs/NAME_map.png"""
import argparse, json, math, os
import numpy as np
from scipy import ndimage

RES, LOW, HIGH, REACH = 0.10, 0.90, 1.70, 8.0          # cell size; height band above the floor (m); rays longer than REACH are cut
BODY = 0.45                                            # radius around the drone's centre that is surely free (prop tips at 0.373 m)
HERE = os.path.dirname(os.path.abspath(__file__))


class Grid:
    """One floor: for every 10 cm cell of a square of SIZE metres around the start, and every 10 cm layer of the height band,
    in how many scans something was hit there (hit) and a ray passed through (free). Counts stop at 255."""
    SIZE = 120.0; LAYERS = int(round((HIGH - LOW) / RES))
    def __init__(self, x0, y0):
        n = int(self.SIZE / RES); self.x0, self.y0 = x0 - self.SIZE / 2, y0 - self.SIZE / 2
        self.hit, self.free = np.zeros((n, n, self.LAYERS), np.uint8), np.zeros((n, n, self.LAYERS), np.uint8); self._dist = self._occ = None
    def ij(self, xy): return np.clip(np.floor((np.asarray(xy) - [self.x0, self.y0]) / RES).astype(np.int64), 0, self.hit.shape[0] - 1)
    def bump(self, a, xy, h):
        """Add one to the cells (x, y, height above the floor), each cell once."""
        i = self.ij(xy); k = np.clip(((h - LOW) / RES).astype(np.int64), 0, self.LAYERS - 1); n = self.hit.shape[0]
        c = np.unique((i[:, 0] * n + i[:, 1]) * self.LAYERS + k); c3 = np.unravel_index(c, a.shape); a[c3] = np.minimum(a[c3], 254) + 1
    def occupied(self):
        """For the drone at flight height: something was hit in any layer (in two scans or more)."""
        if self._occ is None: self._occ = (self.hit >= 2).any(axis=2)
        return self._occ
    def known_free(self, low=LOW):
        """Seen empty in every layer of the band from height `low` up, and never hit in any layer. Seen in some layers only = unknown.
        low=LOW (strict) for checking the map. Planning uses low=1.2: within ~3 m the LiDAR (at 1.38 m, looking at most 7 degrees down)
        cannot see the lowest layers at all, so nothing near the drone would ever count as free. Low things still get hit by rays
        from farther away, and one hit in any layer makes the cell occupied."""
        k = int(round((low - LOW) / RES)); return (self.free[:, :, k:] > 0).all(axis=2) & ~self.occupied()
    def distance(self):
        """Distance (m) from every cell to the nearest occupied cell. Unknown space counts as free here; the safety filter decides about unknown."""
        if self._dist is None: self._dist = ndimage.distance_transform_edt(~self.occupied()) * RES
        return self._dist


class Mapper:
    def __init__(self): self.floors = {}
    def add(self, pts, origin, floor, floor_z):
        """pts: one scan in the building frame (N x 3); origin: where the LiDAR was; floor: floor number; floor_z: height of that floor."""
        g = self.floors.get(floor) or self.floors.setdefault(floor, Grid(*origin[:2])); g._dist = g._occ = None
        o = np.array([*origin[:2], origin[2] - floor_z]); P = np.column_stack([pts[:, :2], pts[:, 2] - floor_z])   # heights above this floor
        d = P - o; L = np.linalg.norm(d, axis=1); Lh = np.linalg.norm(d[:, :2], axis=1); keep = (L > 0.05) & (Lh < 30); P, d, L = P[keep], d[keep], L[keep]
        wall = (P[:, 2] > LOW) & (P[:, 2] < HIGH) & (L < REACH)
        g.bump(g.hit, P[wall, :2], P[wall, 2])
        # the part of each ray inside the height band: t from 0 (LiDAR) to 1 (the point)
        with np.errstate(divide="ignore", invalid="ignore"):
            tl, th = (LOW - o[2]) / d[:, 2], (HIGH - o[2]) / d[:, 2]
        t0 = np.where(d[:, 2] == 0, 0, np.clip(np.minimum(tl, th), 0, 1)); t1 = np.where(d[:, 2] == 0, 1, np.clip(np.maximum(tl, th), 0, 1))
        t1 = np.minimum(t1, REACH / L); t1 = np.where(wall, np.minimum(t1, 1 - RES / L), t1)          # do not clear the cell the point hit
        n = np.maximum(0, np.ceil((t1 - t0) * L / (RES / 2))).astype(int); ok = n > 0
        ray = np.repeat(np.nonzero(ok)[0], n[ok]); step = np.arange(len(ray)) - np.repeat(np.cumsum(n[ok]) - n[ok], n[ok])
        t = t0[ray] + (step + 0.5) * (RES / 2) / L[ray]; q = o + d[ray] * t[:, None]
        g.bump(g.free, q[:, :2], q[:, 2])
    def here(self, pos, floor):
        """Where the drone is, the space is free in every layer: it is there. (The LiDAR cannot see the lowest layers close by.)"""
        g = self.floors.get(floor)
        if g is None: return
        c = g.ij(pos[:2]); r = int(np.ceil(BODY / RES)); di, dj = np.mgrid[-r:r + 1, -r:r + 1]; m = (di ** 2 + dj ** 2) * RES ** 2 <= BODY ** 2
        i, j = c[0] + di[m], c[1] + dj[m]; g.free[i, j] = np.maximum(g.free[i, j], 1); g._dist = g._occ = None
    def clearance(self, floor, xy):
        """Distance (m) from point(s) xy to the nearest wall on this floor; 0 if the floor has no map yet."""
        g = self.floors.get(floor)
        if g is None: return np.zeros(len(np.atleast_2d(xy)))
        i = g.ij(np.atleast_2d(xy)); return g.distance()[i[:, 0], i[:, 1]]
    def frontiers(self, floor, min_cells=8):
        """Groups of free cells that touch unknown space: [(x, y, size in cells)], biggest first."""
        g = self.floors[floor]; free = g.known_free(); unknown = ~free & ~g.occupied()
        edge = free & ndimage.binary_dilation(unknown); lab, n = ndimage.label(edge, np.ones((3, 3)))
        out = []
        for k, sl in enumerate(ndimage.find_objects(lab), 1):
            ii, jj = np.nonzero(lab[sl] == k)
            if len(ii) >= min_cells: out.append((g.x0 + (ii.mean() + sl[0].start + .5) * RES, g.y0 + (jj.mean() + sl[1].start + .5) * RES, len(ii)))
        return sorted(out, key=lambda f: -f[2])


if __name__ == "__main__":
    import sys; sys.path.insert(0, f"{HERE}/../building")
    import layout as BL, replay_node as RN
    from nav_msgs.msg import Odometry
    from scipy.spatial.transform import Rotation as R, Slerp
    ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--pose", default="truth", choices=["truth", "lio"]); ap.add_argument("--load"); a = ap.parse_args()
    plan = json.load(open(f"{HERE}/../building/worlds/{a.name}.json")); levels = np.array(plan["levels"])
    M = Mapper(); used = 0
    if a.load:                                                                   # a map saved by mapper_node.py --save during a live flight
        Z = np.load(a.load); sx, sy = plan["entry"]["start"][:2]                 # live maps are in the take-off frame: move them to the building
        for k in sorted({int(f.split("_")[0]) for f in Z.files}):
            g = Grid(0, 0); g.hit, g.free, g.x0, g.y0 = Z[f"{k}_hit"], Z[f"{k}_free"], float(Z[f"{k}_x0"]) + sx, float(Z[f"{k}_y0"]) + sy; M.floors[k] = g
        used = "live"
    else:
        E = np.loadtxt(f"{HERE}/runs/{a.name}_lio.csv", delimiter=",", skiprows=1); row, off, pts = RN.scans(a.name, E)
        T = np.array([(RN.secs(m.header), m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z, *[getattr(m.pose.pose.orientation, c) for c in "xyzw"]) for m in RN.read(a.name, "/ground_truth/odom", Odometry)])
        tpos = lambda t: np.array([np.interp(t, T[:, 0], T[:, c]) for c in (1, 2, 3)]); trot = Slerp(T[:, 0], R.from_quat(T[:, 4:8]))
        start = trot(E[0, 0]) * R.from_quat(E[0, 4:8]).inv(); p0 = tpos(E[0, 0])      # lio: placed in the building with its first pose only, as eval_lio.py does
        for k, i in enumerate(row):
            t = E[i, 0]
            if not T[0, 0] <= t <= T[-1, 0]: continue
            if a.pose == "truth": pos, rot = tpos(t), trot(t)
            else: pos, rot = start.apply(E[i, 1:4] - E[0, 1:4]) + p0, start * R.from_quat(E[i, 4:8])
            z = tpos(t)[2]; fl = int(np.clip(np.searchsorted(levels, z + .5, side="right") - 1, 0, len(levels) - 1))
            if abs(z - levels[fl] - BL.FLY) > 0.3: continue                               # take-off, landing and stairs: not mapped
            P = pts[off[k]:off[k + 1]].astype(float); M.add(rot.apply(P) + pos, pos + rot.apply([0, 0, .13]), fl, levels[fl]); used += 1; M.here(pos, fl)
    sp = BL.Space(plan); X0, Y0, X1, Y1 = plan["footprint"]; band = {k: sp.grid(k, (LOW, HIGH)) for k in M.floors}; depth = {k: ndimage.distance_transform_edt(band[k] <= 0) * sp.RES for k in M.floors}   # how deep inside something   # real distance to anything in the same height band
    print(f"{a.name}: " + ("live map (own position)" if a.load else f"{used} scans mapped ({a.pose} position)") + ", 10 cm cells.  Compared with the real building at flight height:")
    print(f"{'floor':>5} {'walls right':>12} {'free but solid':>15} {'...over 10 cm deep':>19} {'seen of the inside':>19} {'frontiers left':>15}")
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    f, ax = plt.subplots(1, len(M.floors), figsize=(5 * len(M.floors), 4)); ax = np.atleast_1d(ax); worst = 0
    for n, (fl, g) in enumerate(sorted(M.floors.items())):
        occ, free = g.occupied(), g.known_free(); ii, jj = np.nonzero(occ | free); x, y = g.x0 + (ii + .5) * RES, g.y0 + (jj + .5) * RES
        si, sj = np.clip(((x - sp.x0) / sp.RES).astype(int), 0, sp.shape[0] - 1), np.clip(((y - sp.y0) / sp.RES).astype(int), 0, sp.shape[1] - 1)
        real = band[fl][si, sj]; is_occ = occ[ii, jj]; inside = (x > X0) & (x < X1) & (y > Y0) & (y < Y1)
        right = np.mean(real[is_occ] <= 0.10); bad = np.mean(real[~is_occ] <= 0.0); deep = np.mean(depth[fl][si, sj][~is_occ] > 0.10); worst = max(worst, deep)
        gi, gj = np.mgrid[0:sp.shape[0], 0:sp.shape[1]]; gx, gy = sp.x0 + (gi + .5) * sp.RES, sp.y0 + (gj + .5) * sp.RES
        room = (band[fl] > 0.0) & (gx > X0) & (gx < X1) & (gy > Y0) & (gy < Y1)                   # real free space inside the building
        seen = np.sum(~is_occ & inside & (real > 0)) * RES * RES / (room.sum() * sp.RES * sp.RES)
        fr = M.frontiers(fl); print(f"{fl:>5} {100 * right:>11.1f}% {100 * bad:>14.2f}% {100 * deep:>18.2f}% {100 * seen:>18.1f}% {len(fr):>15}")
        img = np.full(occ.shape, .6); img[free] = 1; img[occ] = 0; s = g.ij([[X0 - 2, Y0 - 2], [X1 + 2, Y1 + 2]])
        ax[n].imshow(img[s[0, 0]:s[1, 0], s[0, 1]:s[1, 1]].T, origin="lower", cmap="gray", extent=(X0 - 2, X1 + 2, Y0 - 2, Y1 + 2), vmin=0, vmax=1)
        ax[n].contour(gx[:, 0], gy[0], (band[fl] > 0).T, levels=[.5], colors="r", linewidths=.4)
        if fr: ax[n].plot([q[0] for q in fr], [q[1] for q in fr], "c.", ms=4)
        ax[n].set_title(f"floor {fl}: black = wall in map, red = real wall"); ax[n].set_aspect("equal")
    f.tight_layout(); f.savefig(f"{HERE}/runs/{a.name}_map.png", dpi=90)
    print("walls right = occupied cells within 10 cm of a real surface.  free but solid = cells marked free whose centre is inside something;\n"
          "...over 10 cm deep = of those, more than 10 cm inside (not just a cell on the edge of a wall). This one should be ~0.")
    np.savez_compressed(f"/tmp/claude-1000/s/367539663275/scratchpad/map_{a.name}_{a.pose}.npz", **{f"{k}_{w}": getattr(g, w) for k, g in M.floors.items() for w in ('hit', 'free', 'x0', 'y0')}) if os.path.isdir('/tmp/claude-1000/s/367539663275/scratchpad') else None
    print(f"picture: runs/{a.name}_map.png;  " + ("PASS" if worst < 0.005 else "FAIL") + " (pass = under 0.5% of free cells more than 10 cm inside something)")
