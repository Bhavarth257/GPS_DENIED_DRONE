"""Plan a tour that flies through every door and every stairwell of a building and comes back to the entry.
Returns steps: dicts with p = (x, y, z), v = speed limit, and optionally door / stairs = what this step passes through."""
import heapq, math
import numpy as np
import layout as L

SAFE = 0.44       # the planner keeps the drone's centre this far from everything (0.373 m is the propeller tip)
CRUISE, DOOR, STAIR = 1.3, 0.8, 0.8
LOOK_CLEAR = 1.0  # m: the search stops this far from everything in a room, if the room is big enough
LOOK_RANGE = 5.0  # m: a room's spots together see all of it within this distance (the depth camera reaches 8 m)

class Planner:
    def __init__(self, d, search=False):
        self.d, self.sp, self.search, self.searched = d, L.Space(d), search, set(); self.zone = {c["id"]: c["id"] for c in d["cells"]}       # cells joined without a wall are one zone
        for _ in d["cells"]:
            for a, b in d["joined"]: m = min(self.zone[a], self.zone[b]); self.zone[a] = self.zone[b] = m
        self.zone["outside"] = "outside"; self.steps = []; self.k = 0
        self.rect = {}
        for c in d["cells"]: self.rect.setdefault(self.zone[c["id"]], []).append(c["rect"])

    def z(self): return self.d["levels"][self.k] + L.FLY
    def add(self, p, v, **kw): self.steps.append(dict(p=tuple(float(x) for x in p), v=v, **kw)); self.at = p

    def path(self, a, b):
        """A* on the clearance map (prefers the middle of open space), then straightened."""
        sp, C = self.sp, self.sp.clear[self.k]; R = sp.RES; q = 2; s, g = [tuple(v // q for v in sp.ij(*p[:2])) for p in (a, b)]; n = C.shape[0] // q, C.shape[1] // q; c = C[q // 2::q, q // 2::q]; best = {s: 0.0}; prev = {}; heap = [(0.0, s)]
        while heap:
            _, u = heapq.heappop(heap)
            if u == g: break
            for dx, dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
                w = u[0] + dx, u[1] + dy
                if not (0 <= w[0] < n[0] and 0 <= w[1] < n[1]) or (c[w] < SAFE + .02 and w != g and math.dist(w, g) > 3 and math.dist(w, s) > 3) or c[w] < .40: continue
                e = best[u] + math.hypot(dx, dy) * (1 + 1.5 * max(0, .8 - c[w]))
                if e < best.get(w, 1e9): best[w] = e; prev[w] = u; heapq.heappush(heap, (e + math.dist(w, g), w))
        assert g in best, f"no path on floor {self.k} from {a} to {b}"
        P = [g]
        while P[-1] != s: P.append(prev[P[-1]])
        P = [tuple(a[:2])] + [(sp.x0 + (i * q + q // 2 + .5) * R, sp.y0 + (j * q + q // 2 + .5) * R) for i, j in P[::-1][1:-1]] + [tuple(b[:2])]; out = [P[0]]; i = 0
        while i < len(P) - 1:                              # furthest point that can be reached in a straight line
            j = next((j for j in range(len(P) - 1, i + 1, -1) if self.clear_line(P[i], P[j])), i + 1); out.append(P[j]); i = j
        return out[1:]

    def clear_line(self, a, b):
        pts = L.dense([a, b]); i = ((pts[:, 0] - self.sp.x0) / self.sp.RES).astype(int); j = ((pts[:, 1] - self.sp.y0) / self.sp.RES).astype(int); return self.sp.clear[self.k][i, j].min() > SAFE + .06

    def go(self, b):
        if math.dist(self.at[:2], b[:2]) > .02: [self.add((*p, self.z()), CRUISE) for p in self.path(self.at, b)]

    def sides(self, q):
        """Waypoints 0.9 m before and after a door, each with the zone it lies in."""
        out = []
        for s in (-1, 1): p = [0, 0]; p[q["axis"]] = q["at"] + s * .9; p[1 - q["axis"]] = q["centre"]; out.append(tuple(p))
        inside = lambda z, p: z != "outside" and any(r[0] < p[0] < r[2] and r[1] < p[1] < r[3] for r in self.rect[z]); a, b = self.zone[q["a"]], self.zone[q["b"]]
        return {a: out[0], b: out[1]} if inside(a, out[0]) else {a: out[1], b: out[0]}

    def cross(self, q, to):
        frm = next(z for z in self.sides(q) if z != to); s = self.sides(q); self.go(s[frm]); self.add((*s[to], self.z()), DOOR, door=q["id"])

    def floor_doors(self, zone, leave):
        """Every door of this floor once, nearest first, going into each room and back out. `leave` = doors flown separately."""
        seen = set(leave)
        def visit(zone):
            if self.search: self.look_around(zone)
            while True:
                todo = [q for q in self.d["doors"] if q["floor"] == self.k and q["id"] not in seen and zone in (self.zone[q["a"]], self.zone[q["b"]])]
                if not todo: return
                q = min(todo, key=lambda q: math.dist(self.sides(q)[zone], self.at[:2])); seen.add(q["id"]); to = next(z for z in self.sides(q) if z != zone); self.cross(q, to); visit(to); self.cross(q, zone)
        visit(zone)

    def look_spots(self, zone):
        """Where to stop and turn once in this room. Big or L-shaped rooms get more than one spot: spots are added until
        nearly all the room is within LOOK_RANGE of a spot, with nothing tall in between. Spots keep LOOK_CLEAR from everything if they can."""
        sp = self.sp; q = 5; gi, gj = np.mgrid[q // 2:sp.shape[0]:q, q // 2:sp.shape[1]:q]; gx, gy = sp.x0 + (gi + .5) * sp.RES, sp.y0 + (gj + .5) * sp.RES   # every 0.5 m
        inside = np.zeros(gx.shape, bool)
        for r in self.rect[zone]: inside |= (gx > r[0]) & (gx < r[2]) & (gy > r[1]) & (gy < r[3])
        C = np.where(inside, sp.clear[self.k][gi, gj], 0); free = inside & (C > .15)
        if C.max() < SAFE + .15 or not free.any(): return []                     # too cramped to turn safely
        cand = np.argwhere(C >= min(C.max(), LOOK_CLEAR)); todo = np.argwhere(free); P = np.stack([gx, gy], -1)
        see = np.zeros((len(cand), len(todo)), bool)                             # which cells each spot can see
        for n, c in enumerate(cand):
            v = P[tuple(todo.T)] - P[tuple(c)]; dist = np.hypot(*v.T); near = dist < LOOK_RANGE; s = np.linspace(0, 1, 40)[:, None, None]
            pts = P[tuple(c)] + s * v[near][None]; ii, jj = ((pts[..., 0] - sp.x0) / sp.RES).astype(int), ((pts[..., 1] - sp.y0) / sp.RES).astype(int)
            see[n, np.nonzero(near)[0]] = (sp.clear[self.k][ii, jj] > 0).all(0)
        mx, my = gx[inside].mean(), gy[inside].mean(); middle = np.hypot(P[tuple(cand.T)][:, 0] - mx, P[tuple(cand.T)][:, 1] - my)
        left, out = np.ones(len(todo), bool), []
        while left.sum() > 0.1 * len(todo) and len(out) < 4:
            gain = (see & left).sum(1) - 0.01 * middle                           # most new cells seen; ties go to the middle
            n = int(np.argmax(gain))
            if (see[n] & left).sum() == 0: break
            out.append(tuple(float(v) for v in P[tuple(cand[n])])); left &= ~see[n]
        return out

    def look_around(self, zone):
        """Search: fly to the room's look spot and turn once there (the camera sees only 87 degrees ahead)."""
        if (zone, self.k) in self.searched or zone == "outside": return
        self.searched.add((zone, self.k)); spots = self.look_spots(zone)
        while spots:
            p = min(spots, key=lambda p: math.dist(p, self.at[:2])); spots.remove(p)       # nearest first
            try: self.go(p)
            except AssertionError: continue
            self.add((*p, self.z()), CRUISE, look=f"{zone} floor {self.k}")

    def climb(self, s, k, down=False):
        P = L.stair_path(self.d, s, k); P = P[::-1] if down else P
        if math.dist(self.at[:2], P[0][:2]) > .02: self.add((*P[0][:2], self.z()), DOOR)
        for p in P[1:]: self.add(p, STAIR, stairs=f"{s['id']} {k}-{k + 1}")
        self.k = k + (0 if down else 1)

    def tour(self, floors=None):
        """Every door and stairwell (floors=None), or only the rooms of the floors given: up one stairwell, the rooms, down the other."""
        d = self.d; n = len(d["levels"]); floors = set(range(n) if floors is None else floors); top = max(floors); start = d["entry"]["start"]; entry = next(q for q in d["doors"] if q["b"] == "outside"); up, down = d["stairs"][0], d["stairs"][-1]; doors = {(s["id"], k): next(q for q in d["doors"] if q["a"] == s["cells"][k]) for s in d["stairs"] for k in range(n)}
        self.at = (*start[:2], self.z()); self.add(self.at, CRUISE); pub = self.zone[entry["a"]]; self.cross(entry, pub); hall0 = self.zone[doors[up["id"], 0]["b"]]; lobby = None
        if pub != hall0: lobby = next(q for q in d["doors"] if q["floor"] == 0 and {self.zone[q["a"]], self.zone[q["b"]]} == {pub, hall0}); self.cross(lobby, hall0)      # entry through a lobby
        for k in range(top + 1):
            q = doors[up["id"], k]; hall = self.zone[q["b"]]; leave = {entry["id"], q["id"]} | ({lobby["id"]} if lobby else set())
            if k and (k in floors or k == top): self.cross(q, hall)
            if k in floors: self.floor_doors(hall, leave)
            if k < top: self.cross(q, self.zone[q["a"]]) if (k in floors or k == 0) else None; self.climb(up, k)
        q = doors[down["id"], top]; self.cross(q, self.zone[q["a"]])
        for k in range(top - 1, -1, -1): self.climb(down, k, True)
        q = doors[down["id"], 0]; self.cross(q, self.zone[q["b"]])
        if lobby: self.cross(lobby, pub)
        self.cross(entry, "outside"); self.add((*start[:2], self.z()), CRUISE)
        stairdoors = set() if len(floors) == n else {q["id"] for q in doors.values()}      # a part tour need not pass every stairwell door
        miss = {q["id"] for q in d["doors"] if q["floor"] in floors} - stairdoors - {s.get("door") for s in self.steps}; assert not miss, f"doors not visited: {miss}"
        P = L.dense([s["p"] for s in self.steps]); self.clearance = float(self.sp.distance(P).min()); assert self.clearance > .40, f"route passes {self.clearance:.2f} m from something"
        t = sum(math.dist(a["p"], b["p"]) / b["v"] + b["v"] for a, b in zip(self.steps, self.steps[1:])); return self.steps, dict(steps=len(self.steps), metres=round(sum(math.dist(a["p"], b["p"]) for a, b in zip(self.steps, self.steps[1:]))), minutes=round(t / 60, 1), clearance=round(self.clearance, 3))
