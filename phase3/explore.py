"""Frontier exploration on one floor: fly to the nearest place where known free space meets unknown space, look, repeat.
This is the "classical stack" of the plan: the baseline the VLA must beat (method A), and the expert that flies the training buildings.

   Explorer(mapper, floor, area).plan(pos) -> list of (x, y) waypoints to the next frontier, or None when nothing is left
     area: (x0, y0, x1, y1) where to search (the operator's geofence on the GCS); frontiers outside it are ignored.

How it picks: shortest path (Dijkstra on the map's 10 cm cells, 8 neighbours) through cells that are known free and at least
RADIUS from a wall in the map (10 cm cells: a 0.90 m door shows only 0.40-0.45 m); cells near walls cost more, so paths keep to the middle of corridors and doors. The goal is the
nearest frontier cell that is part of a frontier at least 0.8 m long (smaller ones are corners the LiDAR will see on the way).
"Free" for planning: the layers from 1.3 m up seen empty, and never a hit in any layer. The lowest layers near the drone are never
seen (the LiDAR looks at most 7 degrees down); low things are still caught as hits from farther away. The drone's own spot is
always free (mapper.here()): otherwise the blind ring around it would be the nearest "frontier" forever.
Exact passing of doors is not this module's job: door_finder.py and the safety filter do that with the live LiDAR.

Offline check, no simulator (about a minute):  python3 explore.py val_04 [--floor 1] [--minutes 10]
  A simulated drone with a simulated LiDAR (rays in the real building geometry) explores one floor from where it comes in.
  The explorer's commands go through safety_filter.py, as they will on the real drone.
  Prints how much of the floor it has seen over time and the smallest true gap to anything; picture runs/NAME_explore_F.png"""
import argparse, json, math, os
import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
import mapper as MP

RADIUS, MIN_FRONTIER, PLAN_LOW = 0.373, 8, 1.3
HERE = os.path.dirname(os.path.abspath(__file__))


class Explorer:
    def __init__(self, mapper, floor, area): self.m, self.floor, self.area, self.done = mapper, floor, area, []
    def plan(self, pos):
        for _ in range(10):                                                     # a goal within 0.3 m of the drone: cross it off, try the next
            path = self._plan(pos)
            if path is None or np.hypot(path[-1][0] - pos[0], path[-1][1] - pos[1]) > 0.3: return path
            self.done.append(path[-1])
        return None
    def _graph(self, pos):
        """Dijkstra from the drone over cells it fits in. Returns what plan() and route() need."""
        g = self.m.floors[self.floor]; free = g.known_free(PLAN_LOW); dist = g.distance()
        ii, jj = np.nonzero(free); i0, i1, j0, j1 = ii.min() - 1, ii.max() + 2, jj.min() - 1, jj.max() + 2
        F, D = free[i0:i1, j0:j1], dist[i0:i1, j0:j1]; ok = F & (D > RADIUS); H, W = F.shape
        s = g.ij(pos[:2]) - [i0, j0]
        if not (0 <= s[0] < H and 0 <= s[1] < W): return None
        ok[s[0], s[1]] = True                                                   # where the drone is, it fits
        cost = 1 + 2.0 / np.maximum(D, 0.1)                                     # near walls is more expensive
        idx = np.arange(H * W).reshape(H, W); rows, cols, w = [], [], []
        for di, dj in ((0, 1), (1, 0), (1, 1), (1, -1)):
            sa = (slice(0, H - di), slice(max(0, -dj), W - max(0, dj))); sb = (slice(di, H), slice(max(0, dj), W - max(0, -dj)))
            both = ok[sa] & ok[sb]; ia, ib = idx[sa][both], idx[sb][both]; step = math.hypot(di, dj) * MP.RES
            c = step * (cost[sa][both] + cost[sb][both]) / 2; rows += [ia, ib]; cols += [ib, ia]; w += [c, c]
        G = coo_matrix((np.concatenate(w), (np.concatenate(rows), np.concatenate(cols))), shape=(H * W, H * W)).tocsr()
        dd, pred = dijkstra(G, indices=s[0] * W + s[1], return_predecessors=True)
        x, y = g.x0 + (np.arange(i0, i1) + .5) * MP.RES, g.y0 + (np.arange(j0, j1) + .5) * MP.RES
        return dict(g=g, F=F, ok=ok, dd=dd, pred=pred, x=x, y=y, W=W, i0=i0, i1=i1, j0=j0, j1=j1)
    @staticmethod
    def _walk(G, k):
        path = []
        while k >= 0: path.append(k); k = G["pred"][k]
        P = [(G["x"][k // G["W"]], G["y"][k % G["W"]]) for k in path[::-1]]
        return [p for n, p in enumerate(P) if n % 5 == 0 or n == len(P) - 1]   # a waypoint every 0.5 m
    def route(self, pos, goal):
        """Shortest path to the reachable cell nearest to goal (x, y): for flying home."""
        G = self._graph(pos)
        if G is None: return None
        X, Y = np.meshgrid(G["x"], G["y"], indexing="ij"); far = (X - goal[0]) ** 2 + (Y - goal[1]) ** 2
        far = np.where(np.isfinite(G["dd"]).reshape(far.shape), far, np.inf).ravel(); return self._walk(G, int(np.argmin(far)))
    def _plan(self, pos):
        G = self._graph(pos)
        if G is None: return None
        g, F, ok, dd, x, y = G["g"], G["F"], G["ok"], G["dd"], G["x"], G["y"]
        # frontier cells: free, next to unknown, inside the search area, part of a big enough frontier
        unknown = ~F & ~g.occupied()[G["i0"]:G["i1"], G["j0"]:G["j1"]]           # not yet confirmed free, and no wall seen
        edge = F & ndimage.binary_dilation(unknown, np.ones((3, 3)))
        x0, y0, x1, y1 = self.area; edge &= ((x > x0) & (x < x1))[:, None] & ((y > y0) & (y < y1))[None, :]
        for dx, dy in self.done: edge &= ((x - dx) ** 2)[:, None] + ((y - dy) ** 2)[None, :] > 1.0
        lab, n = ndimage.label(edge, np.ones((3, 3))); size = ndimage.sum(edge, lab, np.arange(n + 1)); edge &= size[lab] >= MIN_FRONTIER
        # the frontier cell itself may be too close to a wall to stand on: aim at the nearest reachable cell within 0.5 m of it
        near = ndimage.binary_dilation(edge, np.ones((11, 11))) & ok; cand = np.nonzero(near.ravel() & np.isfinite(dd))[0]
        if not len(cand): return None
        return self._walk(G, cand[np.argmin(dd[cand])])


class FakeLidar:
    """Rays in the real building geometry at 5 cm steps, for the offline check. 240 directions x 13 heights (-7 to +52 degrees, like the real one), up to 8 m."""
    def __init__(self, sp, k, level):
        self.sp, self.level = sp, level; self.layers = np.stack([sp.grid(k, (h, h + 0.1)) <= 0 for h in np.arange(MP.LOW - 0.1, MP.HIGH + 0.1, 0.1)])
        az, el = np.radians(np.arange(0, 360, 1.5)), np.radians([-7, -5, -3, -1, 1, 3, 6, 10, 15, 22, 30, 40, 52])
        A, E = np.meshgrid(az, el); self.dirs = np.column_stack([np.cos(E.ravel()) * np.cos(A.ravel()), np.cos(E.ravel()) * np.sin(A.ravel()), np.sin(E.ravel())])
    def scan(self, origin):
        t = np.arange(0.05, MP.REACH, 0.05); q = origin + self.dirs[:, None, :] * t[None, :, None]; h = q[..., 2] - self.level
        out = (h < MP.LOW - 0.1) | (h >= MP.HIGH + 0.1)                         # left the band: stop there (floor or ceiling side)
        li = np.clip(((h - (MP.LOW - 0.1)) / 0.1).astype(int), 0, len(self.layers) - 1)
        i = np.clip(((q[..., 0] - self.sp.x0) / self.sp.RES).astype(int), 0, self.sp.shape[0] - 1); j = np.clip(((q[..., 1] - self.sp.y0) / self.sp.RES).astype(int), 0, self.sp.shape[1] - 1)
        solid = self.layers[li, i, j]; stop = solid | out
        hit = stop.any(1); out = q[np.arange(len(q)), stop.argmax(1)]
        out[~hit] = origin + self.dirs[~hit] * 30.0                             # nothing within reach: far away, so the map does not take it for a wall
        return out


if __name__ == "__main__":
    import sys; sys.path.insert(0, f"{HERE}/../building"); import layout as BL
    ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--floor", type=int, default=1); ap.add_argument("--minutes", type=float, default=10); a = ap.parse_args()
    plan = json.load(open(f"{HERE}/../building/worlds/{a.name}.json")); k = a.floor; level = plan["levels"][k]; sp = BL.Space(plan); X0, Y0, X1, Y1 = plan["footprint"]
    if k == 0: q = next(q for q in plan["doors"] if q["id"] == plan["entry"]["door"])
    else: q = next(q for q in plan["doors"] if q["a"] == plan["stairs"][0]["cells"][k])          # the stairwell door: where the drone arrives
    pick = []
    for s in (-1, 1):
        p = [0.0, 0.0]; p[q["axis"]] = q["at"] + s * 0.9; p[1 - q["axis"]] = q["centre"]; i, j = sp.ij(*p)
        stair = k > 0 and any(c["rect"][0] < p[0] < c["rect"][2] and c["rect"][1] < p[1] < c["rect"][3] for c in plan["cells"] if c["id"] == q["a"])
        inside = X0 < p[0] < X1 and Y0 < p[1] < Y1
        if not stair and inside: pick.append(p)
    pos = np.array([*pick[0], level + BL.FLY]); M = MP.Mapper(); L = FakeLidar(sp, k, level); ex = Explorer(M, k, (X0, Y0, X1, Y1))
    solid = sp.grid(k, (BL.FLY - 0.25, BL.FLY + 0.30)); real = (solid > 0) & np.outer((np.arange(sp.shape[0]) + .5) * sp.RES + sp.x0 > X0, np.ones(sp.shape[1], bool)) \
        & np.outer((np.arange(sp.shape[0]) + .5) * sp.RES + sp.x0 < X1, np.ones(sp.shape[1], bool)) & ((np.arange(sp.shape[1]) + .5) * sp.RES + sp.y0 > Y0)[None] & ((np.arange(sp.shape[1]) + .5) * sp.RES + sp.y0 < Y1)[None]
    def seen():
        g = M.floors[k]; f = g.known_free(PLAN_LOW); i, j = np.nonzero(real); c = g.ij(np.column_stack([sp.x0 + (i + .5) * sp.RES, sp.y0 + (j + .5) * sp.RES])); return f[c[:, 0], c[:, 1]].mean()
    import safety_filter as SF; from scipy.spatial import cKDTree
    band = sp.grid(k, (BL.FLY + SF.BAND[0], BL.FLY + SF.BAND[1])) <= 0; bi, bj = np.nonzero(band); pts = np.column_stack([sp.x0 + (bi + .5) * sp.RES, sp.y0 + (bj + .5) * sp.RES]); tree = cKDTree(pts)   # the "LiDAR" for the filter
    t, flown, low, trail, log, V, DT, fixes, n = 0.0, 0.0, 9.0, [pos[:2].copy()], [], 1.0, 0.1, 0, 0     # 10 steps a second, a scan every 5th
    M.add(L.scan(pos + [0, 0, .13]), pos + [0, 0, .13], k, level); M.here(pos, k)
    while t < a.minutes * 60:
        path = ex.plan(pos)
        if path is None: break
        stuck, t0 = 0, t
        for wp in path[1:]:                                                     # fly the path through the safety filter; plan again after 3 s
            while np.linalg.norm(wp - pos[:2]) > 0.05 and stuck <= 10:
                d = wp - pos[:2]; want = d / np.linalg.norm(d) * min(V, np.linalg.norm(d) / DT)
                safe, info = SF.safe_velocity(want, pts[tree.query_ball_point(pos[:2], SF.LOOK)] - pos[:2]); fixes += info["changed"] > 0.05
                pos[:2] += safe * DT; flown += np.linalg.norm(safe) * DT; t += DT; n += 1; stuck = stuck + 1 if np.linalg.norm(safe) < 0.1 * V else 0
                low = min(low, float(tree.query(pos[:2])[0]) - RADIUS - sp.RES / 2); trail.append(pos[:2].copy())
                if n % 5 == 0: M.add(L.scan(pos + [0, 0, .13]), pos + [0, 0, .13], k, level); M.here(pos, k)
                if n % 600 == 0: log.append((t, seen()))
            if stuck > 10: ex.done.append(tuple(path[-1])); break               # the filter does not let it go there: give up this goal
            if t - t0 > 3: break
        t += DT                                                                 # planning takes a moment too (and no endless loop)
    s = seen(); g = M.floors[k]
    print(f"{a.name} floor {k}: explored for {t:.0f} s, flew {flown:.0f} m, " + ("no frontier left" if path is None else "time is up"))
    print("seen of the floor:", ", ".join(f"{100 * v:.0f}% at {u / 60:.0f} min" for u, v in log), f"| at the end {100 * s:.1f}%")
    print(f"smallest true gap from the propellers to anything: {100 * low:+.1f} cm; the safety filter changed the explorer's command {fixes} times")
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    occ, free = g.occupied(), g.known_free(PLAN_LOW); img = np.full(occ.shape, .6); img[free] = 1; img[occ] = 0; b = g.ij([[X0 - 1, Y0 - 1], [X1 + 1, Y1 + 1]]); T = np.array(trail)
    plt.figure(figsize=(10, 6)); plt.imshow(img[b[0, 0]:b[1, 0], b[0, 1]:b[1, 1]].T, origin="lower", cmap="gray", extent=(X0 - 1, X1 + 1, Y0 - 1, Y1 + 1), vmin=0, vmax=1)
    plt.plot(T[:, 0], T[:, 1], "b-", lw=.8); plt.plot(*T[0], "go"); plt.title(f"{a.name} floor {k}: explored {100 * s:.0f}% in {t / 60:.1f} min (blue = path)"); plt.gca().set_aspect("equal")
    plt.tight_layout(); plt.savefig(f"{HERE}/runs/{a.name}_explore_{k}.png", dpi=90); print(f"picture: runs/{a.name}_explore_{k}.png")
    print("PASS" if s > 0.9 and low >= 0 else "FAIL", "(pass = more than 90% of the floor seen, nothing touched)")
