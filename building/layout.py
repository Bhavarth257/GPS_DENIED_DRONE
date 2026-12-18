"""Building layouts as plain numbers: rooms, walls, doors, stairs, furniture, people. Same seed = same building.

Everything is made of boxes aligned with x and y, so clearances can be checked exactly. World frame: x east, y north, z up, metres.
A building is a dict that is saved as JSON; make_usd.py turns it into a USD scene. See check() for the hard rules.
"""
import math
import numpy as np
from scipy import ndimage

WALL, OUTER, SLAB, DOOR_H, BASE = 0.15, 0.25, 0.20, 2.10, 0.02   # interior / outer wall thickness, floor slab, door height, ground floor level
LANDING, TREAD, RISER_MAX, RAIL = 1.5, 0.28, 0.175, 0.10
DRONE_R, FLY = 0.373, 1.25          # centre to outermost propeller tip; flight height above the floor
BAND = (FLY - 0.25, FLY + 0.30)     # heights the drone's body sweeps
PERSON = {"standing": (.66, .42, 1.75), "sitting": (.68, .84, 1.35), "lying": (1.0, 1.75, .45), "crouching": (.8, .84, 1.05)}   # x, y, z before turning
PEOPLE = ["female_adult_business_02", "female_adult_medical_01", "male_adult_medical_01", "female_adult_police_01", "male_adult_construction_01", "male_adult_construction_03"]
r2 = lambda v: round(float(v), 3)


class Building:
    def __init__(self, name, style, seed, floors, height, rng):
        self.d = dict(name=name, style=style, seed=seed, floor_height=r2(height), levels=[r2(BASE + k * height) for k in range(floors)], cells=[], joined=[], doors=[], panes=[], stairs=[], people=[], params={})
        self.rng, self.boxes, self.seats, self.items = rng, [], [], 0

    # ---- pieces ----
    def box(self, kind, mat, floor, lo, hi, item=None, label=None):
        if min(h - l for l, h in zip(lo, hi)) > 1e-4: self.boxes.append(dict(kind=kind, mat=mat, floor=floor, lo=[r2(v) for v in lo], hi=[r2(v) for v in hi], item=item, label=label))

    def cell(self, floor, type_, x0, y0, x1, y1, **kw):
        c = dict(id=f"F{floor}-{sum(c['floor'] == floor for c in self.d['cells']):02d}", floor=floor, type=type_, rect=[r2(x0), r2(y0), r2(x1), r2(y1)], light=kw.pop("light", "normal"), **kw)
        self.d["cells"].append(c); return c

    def shared(self, a, b):
        """Shared edge of two cells: (axis the wall is perpendicular to, position, from, to) or None."""
        A, B = a["rect"], b["rect"]
        for ax in (0, 1):
            o = 1 - ax; lo, hi = max(A[o], B[o]), min(A[o + 2], B[o + 2])
            for p, q in ((A[ax + 2], B[ax]), (B[ax + 2], A[ax])):
                if abs(p - q) < 1e-3 and hi - lo > 1e-3: return ax, p, lo, hi
        return None

    def door(self, a, b, width, at=None):
        """Door between two cells (b None = outside, on the west wall). `at` = 0..1 along the usable edge."""
        ax, p, lo, hi = self.shared(a, b) if b else (0, a["rect"][0], a["rect"][1], a["rect"][3])
        m = OUTER / 2 + .10 + width / 2; lo, hi = lo + m, hi - m
        assert hi >= lo - 1e-6, f"no space for a {width} m door in {a['id']}"
        c = lo + (hi - lo) * (self.rng.random() if at is None else at)
        self.d["doors"].append(dict(id=f"D{len(self.d['doors']):03d}", floor=a["floor"], a=a["id"], b=b["id"] if b else "outside", axis=ax, at=r2(p), centre=r2(c), width=r2(width)))

    def pane(self, floor, axis, at, lo, hi, zlo, zhi, kind):
        self.d["panes"].append(dict(floor=floor, axis=axis, at=r2(at), lo=r2(lo), hi=r2(hi), zlo=r2(zlo), zhi=r2(zhi), kind=kind))

    # ---- walls, floors, stairs from the cells ----
    def structure(self):
        d, H = self.d, self.d["floor_height"]; joined = {frozenset(p) for p in d["joined"]}
        X0, Y0, X1, Y1 = self.footprint = [min(c["rect"][i] for c in d["cells"]) if i < 2 else max(c["rect"][i] for c in d["cells"]) for i in range(4)]; d["footprint"] = self.footprint
        for k, z in enumerate(d["levels"]):
            cells = [c for c in d["cells"] if c["floor"] == k]; top = z + H - SLAB
            for ax in (0, 1):
                o = 1 - ax
                for p in sorted({v for c in cells for v in (c["rect"][ax], c["rect"][ax + 2])}):
                    outer = p in (self.footprint[ax], self.footprint[ax + 2]); t = (OUTER if outer else WALL) / 2
                    cuts = sorted({v for c in cells if p in (c["rect"][ax], c["rect"][ax + 2]) for v in (c["rect"][o], c["rect"][o + 2])}); run = None; runs = []
                    for a, b in zip(cuts, cuts[1:]):
                        m = (a + b) / 2; side = lambda e: next((c["id"] for c in cells if c["rect"][o] < m < c["rect"][o + 2] and c["rect"][ax] < p + e < c["rect"][ax + 2]), None)
                        l, r = side(-.01), side(.01); solid = l != r and frozenset((l, r)) not in joined
                        if solid and run and run[1] == a: run[1] = b
                        elif solid: run = [a, b]; runs.append(run)
                    for a, b in runs: self.wall(k, ax, p, a, b, t, z, top, "outer_wall" if outer else "wall")
        self.slabs(); [self.stair_boxes(s, k) for s in d["stairs"] for k in range(len(d["levels"]) - 1)]

    def wall(self, k, ax, p, a, b, t, z0, z1, mat):
        holes = [(d["centre"] - d["width"] / 2, d["centre"] + d["width"] / 2, z0, z0 + DOOR_H, None) for d in self.d["doors"] if d["floor"] == k and d["axis"] == ax and abs(d["at"] - p) < 1e-3]
        holes += [(q["lo"], q["hi"], z0 + q["zlo"], z0 + q["zhi"], q["kind"]) for q in self.d["panes"] if q["floor"] == k and q["axis"] == ax and abs(q["at"] - p) < 1e-3]
        holes = sorted(h for h in holes if a - 1e-6 <= h[0] and h[1] <= b + 1e-6)
        def put(kind, m, u0, u1, v0, v1, tt=t): lo, hi = [0, 0, v0], [0, 0, v1]; lo[ax], hi[ax], lo[1 - ax], hi[1 - ax] = p - tt, p + tt, u0, u1; self.box(kind, m, k, lo, hi)
        u = a - t
        for h0, h1, v0, v1, fill in holes:
            assert h0 >= u - 1e-6, "openings overlap"
            e = 0 if fill else .004         # the wall stops just behind the door frame, so the two surfaces do not flicker
            put("wall", mat, u, h0 - e, z0, z1); put("wall", mat, h0 - e, h1 + e, v1 + e, z1); put("wall", mat, h0, h1, z0, v0)
            if fill: put("glass", "glass", h0, h1, v0, v1, .01)
            else:       # painted frame around the door, beside and above the opening
                for u0, u1, w0, w1 in ((h0 - .07, h0, z0, v1 + .07), (h1, h1 + .07, z0, v1 + .07), (h0, h1, v1, v1 + .07)): put("frame", "door_frame", u0, u1, w0, w1, t + .015)
            u = h1 + e
        put("wall", mat, u, b + t, z0, z1)

    def slabs(self):
        d, H = self.d, self.d["floor_height"]; X0, Y0, X1, Y1 = self.footprint; e = OUTER / 2
        self.box("ground", "floor", 0, (X0 - e, Y0 - e, 0), (X1 + e, Y1 + e, BASE))
        for k in range(1, len(d["levels"]) + 1):
            z = BASE + k * H; holes = []
            if k < len(d["levels"]):
                for s in d["stairs"]: w = OUTER / 2 if s["y1"] >= Y1 - 1e-3 else WALL / 2; holes.append((s["x0"] + (e if s["x0"] <= X0 + 1e-3 else WALL / 2), s["y_flight"], s["x1"] - (e if s["x1"] >= X1 - 1e-3 else WALL / 2), s["y1"] - w))
            xs = sorted({X0 - e, X1 + e, *(v for h in holes for v in (h[0], h[2]))})
            for a, b in zip(xs, xs[1:]):
                y = Y0 - e
                for h in sorted((h for h in holes if h[0] < (a + b) / 2 < h[2]), key=lambda h: h[1]): self.box("slab", "floor" if k < len(d["levels"]) else "roof", k, (a, y, z - SLAB), (b, h[1], z)); y = h[3]
                self.box("slab", "floor" if k < len(d["levels"]) else "roof", k, (a, y, z - SLAB), (b, Y1 + e, z))

    def stairs_at(self, cells):
        """cells = the stair cell of each floor, all with the same rectangle; the corridor is on the low-y side."""
        x0, y0, x1, y1 = cells[0]["rect"]; X0, Y0, X1, Y1 = min(c["rect"][0] for c in self.d["cells"]), 0, max(c["rect"][2] for c in self.d["cells"]), max(c["rect"][3] for c in self.d["cells"])
        ix0, ix1, iy1 = x0 + (OUTER if x0 <= X0 + 1e-3 else WALL) / 2, x1 - (OUTER if x1 >= X1 - 1e-3 else WALL) / 2, y1 - (OUTER if y1 >= Y1 - 1e-3 else WALL) / 2
        n = math.ceil(self.d["floor_height"] / 2 / RISER_MAX); y_mid = iy1 - LANDING; w = (ix1 - ix0 - RAIL) / 2
        self.d["stairs"].append(dict(id=f"S{len(self.d['stairs'])}", cells=[c["id"] for c in cells], x0=x0, y0=y0, x1=x1, y1=y1, ix0=r2(ix0), ix1=r2(ix1), iy0=r2(y0 + WALL / 2), iy1=r2(iy1), risers=n, flight_width=r2(w), y_flight=r2(y_mid - (n - 1) * TREAD), y_mid=r2(y_mid), x_up=r2(ix0 + w / 2), x_down=r2(ix1 - w / 2)))

    def stair_boxes(self, s, k):
        """Two flights with a half landing: up along the west side, turn, up along the east side."""
        z, H, n = self.d["levels"][k], self.d["floor_height"], s["risers"]; h = H / 2 / n; w = s["flight_width"]; t = .18; xr0, xr1 = s["ix0"] + w, s["ix1"] - w
        for i in range(n - 1):
            a, b = s["y_flight"] + i * TREAD, s["y_flight"] + (i + 1) * TREAD; zt = z + (i + 1) * h
            self.box("stair", "stair", k, (s["ix0"], a, max(z, zt - h - t)), (xr0, b, zt)); self.box("rail", "rail", k, (xr0, a, max(z, zt - h - t)), (xr1, b, zt + .9))
            zt = z + H / 2 + (n - 1 - i) * h
            self.box("stair", "stair", k, (xr1, a, zt - h - t), (s["ix1"], b, zt))
        self.box("stair", "stair", k, (s["ix0"] - .02, s["y_mid"], z + H / 2 - SLAB), (s["ix1"] + .02, s["iy1"] + .02, z + H / 2))
        if k == len(self.d["levels"]) - 2: self.box("rail", "rail", k + 1, (s["ix0"], s["y_flight"] - .08, z + H), (xr1, s["y_flight"], z + H + .95))     # top floor: nothing goes up here

    # ---- furniture ----
    def inner(self, c):
        X0, Y0, X1, Y1 = self.footprint; x0, y0, x1, y1 = c["rect"]; f = lambda v, e: OUTER / 2 if abs(v - e) < 1e-3 else WALL / 2
        return x0 + f(x0, X0), y0 + f(y0, Y0), x1 - f(x1, X1), y1 - f(y1, Y1)

    def door_zones(self, c, depth=1.45, extra=.25):
        out = []
        for d in self.d["doors"]:
            if c["id"] not in (d["a"], d["b"]): continue
            w = d["width"] / 2 + extra; o = 1 - d["axis"]; lo, hi = [0, 0], [0, 0]; lo[d["axis"]], hi[d["axis"]] = d["at"] - depth, d["at"] + depth; lo[o], hi[o] = d["centre"] - w, d["centre"] + w; out.append((*lo, *hi))
        for a, b in self.d["joined"]:                           # keep open edges between cells free
            if c["id"] in (a, b): e = self.shared(*[x for x in self.d["cells"] if x["id"] in (a, b)]); lo, hi = [0, 0], [0, 0]; lo[e[0]], hi[e[0]] = e[1] - 1, e[1] + 1; lo[1 - e[0]], hi[1 - e[0]] = e[2], e[3]; out.append((*lo, *hi))
        return out

    def furnish(self, c, density):
        rng, k = self.rng, c["floor"]; z = self.d["levels"][k]; ix0, iy0, ix1, iy1 = self.inner(c); keep = self.door_zones(c); used = c.setdefault("_used", [])
        hit = lambda r, s, g=0: r[0] < s[2] + g and s[0] < r[2] + g and r[1] < s[3] + g and s[1] < r[3] + g
        free = lambda r, g=.05: r[0] >= ix0 - 1e-6 and r[1] >= iy0 - 1e-6 and r[2] <= ix1 + 1e-6 and r[3] <= iy1 + 1e-6 and not any(hit(r, s) for s in keep) and not any(hit(r, s, g) for s in used)
        panes = [q for q in self.d["panes"] if q["floor"] == k]
        def place(label, x, y, turn, w, d, parts, gap=.05, seat=None, test=True):
            """parts are (mat, u0,v0,z0, u1,v1,z1) with u along the width and v from back (0) to front (d); turn 0: front faces -y, 1: +x, 2: +y, 3: -x."""
            def tr(u, v): u -= w / 2; v -= d / 2; return [(x + u, y - v), (x + v, y + u), (x - u, y + v), (x - v, y - u)][turn]
            a, b = tr(0, 0), tr(w, d); r = (min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1]))
            if test and not free(r, gap): return False
            used.append(r); self.items += 1
            if max(q[6] for q in parts) >= .7 and label != "chair": c.setdefault("_tall", []).append(r)          # big enough to hide behind
            it = f"{label}_{self.items}"
            for m, u0, v0, z0, u1, v1, z1 in parts: p, q = tr(u0, v0), tr(u1, v1); self.box("furniture", m, k, (min(p[0], q[0]), min(p[1], q[1]), z + z0), (max(p[0], q[0]), max(p[1], q[1]), z + z1), it, label)
            if seat: p = tr(*seat[:2]); self.seats.append(dict(cell=c["id"], x=p[0], y=p[1], turn=turn, kind=seat[2]))
            return True
        wood, cloth, metal = (f"{n}_{rng.integers(3)}" for n in ("wood", "cloth", "metal"))
        def chair(x, y, turn, gap=0.0, test=True): return place("chair", x, y, turn, .46, .48, [(cloth, 0, .03, .42, .46, .48, .48), (cloth, .02, 0, .48, .44, .05, .92), ("metal_0", .19, .2, .05, .27, .28, .42), ("metal_0", .05, .08, 0, .41, .42, .05)], gap, (.23, .27, "chair"), test)
        def against(label, w, d, parts, seat=None, tall=False, tries=12):
            for _ in range(tries):
                s = int(rng.integers(4)); L = (ix1 - ix0, iy1 - iy0)[s % 2]
                if L < w + .1: continue
                u = rng.uniform(w / 2, L - w / 2); x, y = [(ix0 + u, iy1 - d / 2 - .01), (ix0 + d / 2 + .01, iy0 + u), (ix0 + u, iy0 + d / 2 + .01), (ix1 - d / 2 - .01, iy0 + u)][s]
                if tall and any(q["axis"] == 1 - s % 2 and abs(q["at"] - (y if s % 2 == 0 else x)) < d + .2 and q["lo"] - w / 2 < (x if s % 2 == 0 else y) < q["hi"] + w / 2 for q in panes): continue    # no cupboard in front of a window
                if place(label, x, y, s, w, d, parts, seat=seat): return s, x, y
            return None
        def shelf(): w = rng.uniform(.8, 1.2); against("shelf", w, .35, [(wood, 0, 0, 0, w, .02, 1.8), (wood, 0, 0, 0, .03, .35, 1.8), (wood, w - .03, 0, 0, w, .35, 1.8)] + [(wood, .03, .02, h, w - .03, .35, h + .03) for h in (.08, .5, .92, 1.34, 1.77)] + [(f"cloth_{i % 3}", .06, .05, h, w * rng.uniform(.4, .9), .27, h + .24) for i, h in enumerate((.53, .95, 1.37))], tall=True)
        def cabinet(): w = rng.uniform(.8, 1.1); against("cabinet", w, .45, [(metal, 0, 0, 0, w, .45, 1.05)])
        def locker(): w = rng.uniform(.9, 1.8); against("locker", w, .5, [(metal, 0, 0, 0, w, .5, 1.9)], tall=True)
        def desk(x, y, turn, w, test=True): return place("desk", x, y, turn, w, .7, [(wood, 0, 0, .71, w, .7, .75), (wood, 0, .05, 0, .04, .65, .71), (wood, w - .04, .05, 0, w, .65, .71), (wood, .04, .05, .3, w - .04, .08, .71), ("screen", w / 2 - .28, .14, .85, w / 2 + .28, .18, 1.18), ("metal_0", w / 2 - .03, .14, .75, w / 2 + .03, .2, .9)], test=test)
        def wall_desk():
            w = rng.uniform(1.2, 1.6)
            for _ in range(12):
                s = int(rng.integers(4)); L = (ix1 - ix0, iy1 - iy0)[s % 2]
                if L < w + .1: continue
                u = rng.uniform(w / 2, L - w / 2); at = lambda off: [(ix0 + u, iy1 - off), (ix0 + off, iy0 + u), (ix0 + u, iy0 + off), (ix1 - off, iy0 + u)][s]
                x, y = at(.36); cx, cy = at(.98)
                if free((cx - .25, cy - .25, cx + .25, cy + .25), 0) and desk(x, y, s, w): chair(cx, cy, (s + 2) % 4); return
        def bed(): w = .95; against("bed", w, 2.0, [("metal_0", 0, 0, .0, w, 2.0, .3), ("sheet", .02, .02, .3, w - .02, 1.98, .5), ("pillow", .15, .08, .5, w - .15, .45, .6), (wood, 0, 0, .3, w, .04, .95)], seat=(w / 2, 1.0, "bed"))
        def sofa(): w = rng.uniform(1.5, 2.0); against("sofa", w, .85, [(cloth, 0, 0, .08, w, .85, .42), (cloth, 0, 0, .42, w, .22, .85), (cloth, 0, .22, .42, .15, .85, .62), (cloth, w - .15, .22, .42, w, .85, .62)], seat=(w / 2, .52, "sofa"))
        def crates():
            x, y, s = rng.uniform(ix0 + .4, ix1 - .4), rng.uniform(iy0 + .4, iy1 - .4), rng.uniform(.45, .65); n = int(rng.integers(1, 4)); place("crates", x, y, 0, s, s, [("crate", .01 * i, .01 * i, i * s, s - .01 * i, s - .01 * i, (i + 1) * s - .01) for i in range(n)], gap=.1 if n < 3 else .9)
        def table(w, d, chairs=True):
            cx, cy = (ix0 + ix1) / 2 + rng.uniform(-.4, .4), (iy0 + iy1) / 2 + rng.uniform(-.4, .4); turn = int(ix1 - ix0 < iy1 - iy0)
            if not place("table", cx, cy, turn, w, d, [(wood, 0, 0, .71, w, d, .75)] + [("metal_0", a, b, 0, a + .06, b + .06, .71) for a in (.05, w - .11) for b in (.05, d - .11)]): return
            for i in range(int(w // .75) if chairs else 0):
                for side in (-1, 1):
                    u, v = -w / 2 + (i + .5) * w / (w // .75), side * (d / 2 + .12)
                    if rng.random() < .85: x, y = (cx + u, cy + v) if turn == 0 else (cx - v, cy + u); chair(x, y, {(0, 1): 0, (0, -1): 2, (1, 1): 3, (1, -1): 1}[(turn, side)], test=False)
        many = lambda f, lo, hi: [f() for _ in range(int(round(rng.uniform(lo, hi) * density)))]
        t = c["type"]; area = (ix1 - ix0) * (iy1 - iy0); big = max(1, area / 20)
        if t == "office": many(wall_desk, 1.5 * big, 3 * big); many(shelf, .5, 2); many(cabinet, 0, 2)
        elif t == "meeting": table(min(2.4, max(1.5, max(ix1 - ix0, iy1 - iy0) - 2.8)), 1.0); many(cabinet, 0, 2)
        elif t == "storage": many(shelf, 2 * big, 4 * big); many(locker, 0, 2); many(crates, 1 * big, 4 * big)
        elif t == "ward": many(bed, 1 * big, 2.5 * big); many(cabinet, 1, 2)
        elif t == "lounge": many(sofa, 1 * big, 2.5 * big); table(1.2, .8, False); many(shelf, 0, 1.5)
        elif t == "lab": many(wall_desk, 1, 2 * big); table(min(2.4, max(1.5, max(ix1 - ix0, iy1 - iy0) - 2.8)), .9, False); many(locker, .5, 2)
        elif t == "open":                                  # columns on a grid, then rows of double desks with clear aisles
            nx, ny = max(1, int((ix1 - ix0) // 6)), max(1, int((iy1 - iy0) // 6)); s = .4
            for i in range(nx):
                for j in range(ny):
                    x, y = ix0 + (i + .5) * (ix1 - ix0) / nx, iy0 + (j + .5) * (iy1 - iy0) / ny; r = (x - s / 2, y - s / 2, x + s / 2, y + s / 2)
                    if free(r): used.append(r); self.box("wall", "column", k, (*r[:2], z), (*r[2:], z + self.d["floor_height"] - SLAB))
            w = rng.uniform(1.3, 1.5); row = 4.2; y = iy0 + 1.9
            while y < iy1 - 2.2:
                x = ix0 + 1.6 + w / 2
                while x < ix1 - 1.4 - w / 2:
                    if rng.random() < density and free((x - w / 2 - .05, y - 1.3, x + w / 2 + .05, y + 1.3)):
                        desk(x, y + .36, 2, w); desk(x, y - .36, 0, w, False); c.setdefault("_tall", []).append((x - w / 2, y - .71, x + w / 2, y + .71)); self.items += 1; self.box("furniture", "cloth_1", k, (x - w / 2, y - .02, z), (x + w / 2, y + .02, z + 1.2), f"screen_{self.items}", "partition")
                        chair(x, y + .98, 0, test=False); chair(x, y - .98, 2, test=False)
                    x += w + (.05 if rng.random() < .6 else 1.5)
                y += row
            many(sofa, 0, 2); many(cabinet, 1, 3)
        elif t in ("corridor", "lobby"):
            if min(ix1 - ix0, iy1 - iy0) > 2.2: many(cabinet, 0, 1)

    # ---- people ----
    def occupied(self, k):
        z = self.d["levels"][k]; return [b for b in self.boxes if b["floor"] == k and b["kind"] not in ("slab", "ground")], z

    def add_people(self, count):
        rng, d = self.rng, self.d; rooms = [c for c in d["cells"] if c["type"] not in ("stair",)]; weights = np.array([1.0 if c["type"] in ("corridor", "lobby") else 3.0 + 3.0 * (c["type"] == "open") for c in rooms]); tries = 0
        todo = [(["standing", "sitting", "lying", "crouching"][i], bool(rng.random() < .65)) for i in rng.choice(4, count, p=[.3, .25, .2, .25])]      # pose, and whether a crouching or lying person must be out of sight of the door
        while todo:
            tries += 1; pose, hide = todo[0]; hide &= pose in ("lying", "crouching")
            if tries > 600: hide = False
            assert tries < 1500, f"no place for a {pose} person"
            c = rooms[rng.choice(len(rooms), p=weights / weights.sum())]; k = c["floor"]; ix0, iy0, ix1, iy1 = self.inner(c); z = d["levels"][k]; turn = int(rng.integers(4)); seat = None
            if pose == "sitting":
                seats = [s for s in self.seats if s["cell"] == c["id"]]
                if not seats: continue
                seat = seats[rng.integers(len(seats))]; f = {0: (0, -1), 1: (1, 0), 2: (0, 1), 3: (-1, 0)}[turn := seat["turn"]]
                if seat["kind"] == "bed": turn = (turn + 1) % 4; f = {0: (0, -1), 1: (1, 0), 2: (0, 1), 3: (-1, 0)}[turn]; x, y = seat["x"] + .42 * f[0], seat["y"] + .42 * f[1]
                else: x, y = seat["x"] + .22 * f[0], seat["y"] + .22 * f[1]
            elif pose == "crouching":                      # right next to a piece of furniture
                near = c.get("_tall", [])
                if not near: continue
                r = near[rng.integers(len(near))]; s = int(rng.integers(4)); g = .46; x, y = [(rng.uniform(r[0], r[2]), r[3] + g), (r[0] - g, rng.uniform(r[1], r[3])), (rng.uniform(r[0], r[2]), r[1] - g), (r[2] + g, rng.uniform(r[1], r[3]))][s]
            else:
                if ix1 - ix0 < 2 or iy1 - iy0 < 2: continue
                x, y = rng.uniform(ix0 + .5, ix1 - .5), rng.uniform(iy0 + .5, iy1 - .5)
            w, l, h = PERSON[pose]; w, l = (l, w) if turn % 2 else (w, l); body = (x - w / 2, y - l / 2, x + w / 2, y + l / 2)
            if pose == "sitting": body = (max(body[0], ix0), max(body[1], iy0), min(body[2], ix1), min(body[3], iy1))
            hit = lambda a, b, g=0: a[0] < b[2] + g and b[0] < a[2] + g and a[1] < b[3] + g and b[1] < a[3] + g
            if body[0] < ix0 or body[1] < iy0 or body[2] > ix1 or body[3] > iy1 or any(hit(body, s) for s in self.door_zones(c)): continue
            if seat is None and any(hit(body, r) for r in c.get("_used", [])): continue
            if any(hit(body, p["_body"], .3) for p in d["people"] if p["floor"] == k): continue
            p = dict(id=f"P{len(d['people'])}", floor=k, cell=c["id"], pose=pose, model=PEOPLE[rng.integers(len(PEOPLE))], x=r2(x), y=r2(y), z=r2(z), yaw_deg=90 * turn, height=h, _body=body)
            view = self.visibility(p, c, .6 if hide else 1.1)
            if view is None: continue
            todo.pop(0); tries = 0
            p["visible_from_door"], p["best_view"] = view; p["partly_hidden"] = bool(view[0] < .6); d["people"].append(p); c.setdefault("_used", []).append(body)
            self.box("person", "person", k, (*body[:2], z), (*body[2:], z + h), p["id"], "person")

    def visibility(self, p, c, most=1.1):
        """Share of the body seen from the nearest door (1.25 m high, just inside) and from the best free spot within 5 m. None if nobody could ever see this person, or the door sees more than `most`."""
        boxes, z = self.occupied(p["floor"]); boxes = [b for b in boxes if b["kind"] not in ("glass", "frame", "person")]; lo, hi = np.array([b["lo"] for b in boxes]), np.array([b["hi"] for b in boxes]); b = p["_body"]; h = p["height"]
        g = np.random.default_rng(1); P = np.stack([g.uniform(b[0] + .1, b[2] - .1, 60), g.uniform(b[1] + .1, b[3] - .1, 60), z + g.uniform(.1, h, 60)], 1)
        ins = ((P[:, None] > lo - .01) & (P[:, None] < hi + .01)).all(2).any(1); P = P[~ins]
        if len(P) < 15: return None
        seen = lambda o: 1 - segments_hit(np.repeat(np.array(o, float)[None], len(P), 0), P, lo, hi).any(1).mean()
        eye = []
        for d in self.d["doors"]:
            if c["id"] in (d["a"], d["b"]): s = 1 if c["rect"][d["axis"]] >= d["at"] - 1e-3 else -1; q = [0, 0, z + FLY]; q[d["axis"]] = d["at"] + .6 * s; q[1 - d["axis"]] = d["centre"]; eye.append(q)
        door = max((seen(e) for e in eye), default=0.0)
        if door > most: return None
        ix0, iy0, ix1, iy1 = self.inner(c); m = .5; gx, gy = np.meshgrid(np.arange(ix0 + m, ix1 - m, .5), np.arange(iy0 + m, iy1 - m, .5)); best = 0.0
        for x, y in zip(gx.ravel(), gy.ravel()):
            if not .7 < math.hypot(x - p["x"], y - p["y"]) < 5: continue
            q = np.array([x, y, z + FLY])
            if (np.linalg.norm(np.maximum(0, np.maximum(lo - q, q - hi)), axis=1) < .42).any(): continue
            best = max(best, seen(q))
            if best > .95: break
        if best < .4: return None
        return r2(door), r2(best)

    def finish(self):
        self.d["boxes"] = self.boxes
        for c in self.d["cells"]: c.pop("_used", None); c.pop("_tall", None)
        for p in self.d["people"]: p.pop("_body", None)
        return self.d


def segments_hit(A, B, lo, hi):
    """Which boxes (columns) each segment A->B (rows) passes through."""
    d = B - A; d = np.where(np.abs(d) < 1e-9, 1e-9, d); t0 = (lo[None] - A[:, None]) / d[:, None]; t1 = (hi[None] - A[:, None]) / d[:, None]
    a, b = np.minimum(t0, t1).max(2), np.maximum(t0, t1).min(2); return (a < b) & (b > 0) & (a < 1)


# ---------------------------------------------------------------- styles
def split(rng, a, b, n, least, first=None, last=None):
    """Cut [a, b] into n pieces, each at least `least` wide (the first and last can need more)."""
    need = np.full(n, float(least)); need[0] = max(least, first or 0); need[-1] = max(need[-1], last or 0); spare = b - a - need.sum(); assert spare >= -1e-6, "strip too short"
    cut = a + np.cumsum(need + spare * rng.dirichlet(np.full(n, 2.0))); return [a, *[r2(v) for v in cut[:-1]], b]

ROOMS = (["office", "meeting", "storage", "ward", "lounge", "lab"], [.36, .16, .16, .10, .10, .12])
LIGHT = (["bright", "normal", "dim", "dark"], [.25, .4, .2, .15])

def generate(name, style, seed, attempt=0):
    rng = np.random.default_rng([seed, attempt]); H = rng.uniform(3.0, 3.6); B = Building(name, style, seed, 5, H, rng); d = B.d; pick = lambda t: str(rng.choice(t[0], p=t[1])); light = lambda: pick(LIGHT)
    cw, N = r2(rng.uniform(1.8, 2.5)), r2(rng.uniform(6.2, 7.4)); n_st = int(rng.integers(1, 3)); sw = r2(rng.uniform(3.1, 3.6)); dens = r2(rng.uniform(.4, 1.0)); glassy = r2(rng.uniform(.15, .6)); dw = lambda: float(rng.choice([.9, .95, 1.0, 1.1, 1.2]))
    rooms_of = {}; stair_cells = [[] for _ in range(n_st)]
    d["params"] = dict(corridor_width=cw, stairwells=n_st, furniture_density=dens, glass_share=glassy, attempt=attempt)
    if style == "ring":                                    # rooms outside, loop corridor, stairs and rooms in the core: never used for training
        o, core = r2(rng.uniform(4.0, 4.8)), r2(rng.uniform(11.5, 14)); W, D = r2(2 * o + 2 * cw + core), r2(2 * o + 2 * cw + N); x0, x1, y0, y1 = o + cw, W - o - cw, o + cw, D - o - cw; st_x = [x0, r2(x1 - sw)][:n_st]
        for k in range(5):
            ring = [B.cell(k, "corridor", o, o, W - o, y0, light=light()), B.cell(k, "corridor", o, y1, W - o, D - o, light=light()), B.cell(k, "corridor", o, y0, x0, y1, light=light()), B.cell(k, "corridor", x1, y0, W - o, y1, light=light())]
            d["joined"] += [[a["id"], b["id"]] for a in ring[:2] for b in ring[2:]]; rs = []
            for ya, yb, c in ((0, o, ring[0]), (D - o, D, ring[1])):
                xs = split(rng, 0, W, int(rng.integers(3, 6)), 3.0, o + 1.8, o + 1.8); rs += [(B.cell(k, pick(ROOMS), a, ya, b, yb, light=light()), c) for a, b in zip(xs, xs[1:])]
            ys = split(rng, o, D - o, 2, 3.0)
            for i, (a, b) in enumerate(zip(ys, ys[1:])):
                lob = k == 0 and i == 0; cell = B.cell(k, "lobby" if lob else pick(ROOMS), 0, a, o, b, light="normal" if lob else light()); hit = max(ring, key=lambda c: (lambda e: e[3] - e[2] if e else 0)(B.shared(cell, c)))
                if lob: entry = cell
                rs.append((cell, hit))
            ys = split(rng, o, D - o, 2, 3.0); rs += [(c := B.cell(k, pick(ROOMS), W - o, a, W, b, light=light()), max(ring, key=lambda q: (lambda e: e[3] - e[2] if e else 0)(B.shared(c, q)))) for a, b in zip(ys, ys[1:])]
            for i, x in enumerate(st_x): stair_cells[i].append(B.cell(k, "stair", x, y0, r2(x + sw), y1, light="normal"))
            a, b = r2(x0 + sw), x1 if n_st == 1 else st_x[1]; xs = split(rng, a, b, int(rng.integers(1, max(2, int((b - a) // 3) + 1))), 2.6); rs += [(B.cell(k, pick(ROOMS), p, y0, q, y1, light=light()), ring[int(rng.integers(2))]) for p, q in zip(xs, xs[1:])]
            rooms_of[k] = (rs, ring)
            for i in range(n_st): B.door(stair_cells[i][k], ring[0], float(rng.choice([1.0, 1.1, 1.2])), .5)
        B.door(entry, None, 1.3, .5)
    else:
        W, S = r2(rng.uniform(20, 31)), r2(rng.uniform(5.2, 7.2)); c0, c1, D = S, r2(S + cw), r2(S + cw + N); st_x = sorted(rng.choice([0.0, r2(W - sw)], n_st, replace=False)) if n_st == 2 or rng.random() < .7 else [r2(rng.uniform(.35, .55) * W)]; d["params"]["style_per_floor"] = []
        for k in range(5):
            kind = style; d["params"]["style_per_floor"].append(kind); xs_ = r2(rng.uniform(.4, .62) * W); rs = []
            if kind == "corridor": pub = [B.cell(k, "corridor", 0, c0, W, c1, light=light())]
            elif kind == "open": pub = [B.cell(k, "open", 0, 0, W, c1, light=light())]
            else: pub = [B.cell(k, "corridor", 0, c0, xs_, c1, light=light()), B.cell(k, "open", xs_, 0, W, c1, light=light())]; d["joined"].append([pub[0]["id"], pub[1]["id"]])
            if kind != "open": e = W if kind == "corridor" else xs_; xs = split(rng, 0, e, int(rng.integers(max(1, int(e // 7)), max(2, int(e // 3.6) + 1))), 3.0); rs += [(B.cell(k, pick(ROOMS), a, 0, b, c0, light=light()), pub[0]) for a, b in zip(xs, xs[1:])]
            at = 0.0
            for i, x in enumerate([*st_x, W]):
                x = float(x)
                if x - at > .5: L = x - at; xs = split(rng, at, x, int(rng.integers(max(1, int(L // 7)), max(2, int(L // 3.6) + 1))), 3.0 if L > 3 else L); rs += [(B.cell(k, pick(ROOMS), a, c1, b, D, light=light()), None) for a, b in zip(xs, xs[1:])]
                if i < n_st: stair_cells[i].append(B.cell(k, "stair", x, c1, r2(x + sw), D, light="normal")); at = r2(x + sw)
            fix = []
            for c, p in rs:
                if p is None: p = max((q for q in pub if B.shared(c, q)), key=lambda q: (lambda e: e[3] - e[2])(B.shared(c, q)))
                fix.append((c, p))
            rooms_of[k] = (fix, pub)
            for i in range(n_st): s = stair_cells[i][k]; B.door(s, max((q for q in pub if B.shared(s, q)), key=lambda q: (lambda e: e[3] - e[2])(B.shared(s, q))), float(rng.choice([1.0, 1.1, 1.2])), .5)
            if k == 0: B.door(pub[0], None, 1.3, .5 if kind != "open" else 1 - (cw / 2) / c1)
    for s in stair_cells: B.stairs_at(s)
    for k, (rs, pub) in rooms_of.items():
        for c, p in rs:
            B.door(c, p, dw()); e = B.shared(c, p); dr = B.d["doors"][-1]
            gaps = [(e[2] + .3, dr["centre"] - dr["width"] / 2 - .25), (dr["centre"] + dr["width"] / 2 + .25, e[3] - .3)]; a, b = max(gaps, key=lambda g: g[1] - g[0])
            if b - a > 1.0 and rng.random() < glassy: w = min(b - a, rng.uniform(1, 2.4)); u = rng.uniform(a, b - w); B.pane(k, e[0], e[1], u, u + w, .15, 2.3, "panel")      # glass panel beside the door
        for i, (c, _) in enumerate(rs):                    # a few rooms also have a door straight into the next room
            for c2, _ in rs[i + 1:]:
                e = B.shared(c, c2)
                if e and e[3] - e[2] > 2.2 and rng.random() < .12: B.door(c, c2, dw())
    for c in d["cells"]:                                   # windows in the outer walls, not in stairwells
        if c["type"] == "stair": continue
        for ax in (0, 1):
            for p, edge in ((c["rect"][ax], 0.0), (c["rect"][ax + 2], (W, D)[ax])):
                if abs(p - edge) > 1e-3: continue
                lo, hi = c["rect"][1 - ax], c["rect"][3 - ax]; n = int((hi - lo) // 3.2)
                for i in range(n):
                    m = lo + (i + .5) * (hi - lo) / n; dr = [q for q in d["doors"] if q["floor"] == c["floor"] and q["axis"] == ax and abs(q["at"] - p) < 1e-3]
                    if all(abs(q["centre"] - m) > 1.6 for q in dr): B.pane(c["floor"], ax, p, m - .65, m + .65, .95, 2.15, "window")
    return complete(B, int(rng.integers(3, 11)), dens)


def complete(B, people, density):
    """Walls, furniture, people, entry and antenna, then the hard rules. Raises AssertionError if a rule is broken."""
    B.structure()
    for c in B.d["cells"]: B.furnish(c, density)
    B.add_people(people); e = next(d for d in B.d["doors"] if d["b"] == "outside"); d = B.d
    d["entry"] = dict(door=e["id"], cell=e["a"], start=[r2(e["at"] - 3.0), e["centre"], 0.0]); d["antenna"] = [r2(e["at"] - 5.0), r2(e["centre"] + 2.0), 2.0]
    B.finish(); check(d); return d


# ---------------------------------------------------------------- the hard rules and ground truth
class Space:
    """Free space for the drone at flight height on every floor, and exact distances to boxes."""
    RES = 0.05
    def __init__(self, d):
        self.d = d; b = [x for x in d["boxes"]]; self.lo, self.hi = np.array([x["lo"] for x in b]), np.array([x["hi"] for x in b]); self.floor = np.array([x["floor"] for x in b]); X0, Y0, X1, Y1 = d["footprint"]; self.x0, self.y0 = X0 - 4, Y0 - 1
        self.shape = int((X1 + 1 - self.x0) / self.RES), int((Y1 + 1 - self.y0) / self.RES); self.clear = [self.grid(k) for k in range(len(d["levels"]))]
    def grid(self, k, band=BAND):
        z = self.d["levels"][k]; g = np.ones(self.shape, bool); m = (self.hi[:, 2] > z + band[0]) & (self.lo[:, 2] < z + band[1])
        for lo, hi in zip(self.lo[m], self.hi[m]): i0, i1 = [max(0, int(math.floor((v - self.x0) / self.RES + .001))) for v in (lo[0], hi[0] + self.RES * .99)]; j0, j1 = [max(0, int(math.floor((v - self.y0) / self.RES + .001))) for v in (lo[1], hi[1] + self.RES * .99)]; g[i0:i1, j0:j1] = False
        return ndimage.distance_transform_edt(g) * self.RES
    def ij(self, x, y): return int((x - self.x0) / self.RES), int((y - self.y0) / self.RES)
    def xy(self, i, j): return self.x0 + (i + .5) * self.RES, self.y0 + (j + .5) * self.RES
    def distance(self, P, below=.22, above=.25):
        """Smallest horizontal distance from each point to a box that overlaps the drone's height range there."""
        P = np.atleast_2d(P); out = np.full(len(P), np.inf)
        for i in range(0, len(P), 500):
            q = P[i:i + 500, None]; v = (self.hi[None, :, 2] > q[..., 2] - below) & (self.lo[None, :, 2] < q[..., 2] + above); e = np.maximum(0, np.maximum(self.lo[None] - q, q - self.hi[None]))[..., :2]; out[i:i + 500] = np.where(v, np.linalg.norm(e, axis=2), np.inf).min(1)
        return out


def stair_path(d, s, k, up=FLY):
    """Waypoints from the landing of floor k to the landing of floor k + 1."""
    z, H = d["levels"][k], d["floor_height"]; yl = min((s["iy0"] + s["y_flight"]) / 2, s["y_flight"] - .55); ym = (s["y_mid"] + s["iy1"]) / 2; a, b = s["x_up"], s["x_down"]; yf, ymid = s["y_flight"], s["y_mid"]
    return [(a, yl, z + up), (a, yf - .25, z + up + .1), (a, ymid - .05, z + H / 2 + up), (a, ym, z + H / 2 + up), (b, ym, z + H / 2 + up), (b, ymid - .05, z + H / 2 + up + .1), (b, yf - .2, z + H + up), (b, yl, z + H + up)]

def dense(P, step=.04):
    P = np.array(P, float); out = [P[:1]]
    for a, b in zip(P, P[1:]): n = max(1, int(np.linalg.norm(b - a) / step)); out.append(a + (b - a) * (np.arange(1, n + 1) / n)[:, None])
    return np.concatenate(out)

def check(d):
    """Hard rules: the drone fits through every door and up every stairwell, and can reach every room from the entry."""
    sp = Space(d); cells = {c["id"]: c for c in d["cells"]}; X0 = d["footprint"][0]; truth = []
    for q in d["doors"]:
        z = d["levels"][q["floor"]] + FLY; a, b = [0, 0, z], [0, 0, z]; a[q["axis"]], b[q["axis"]] = q["at"] - .9, q["at"] + .9; a[1 - q["axis"]] = b[1 - q["axis"]] = q["centre"]
        q["clearance"] = r2(sp.distance(dense([a, b])).min()); assert q["clearance"] >= .44, f"door {q['id']} clearance {q['clearance']}"
    for s in d["stairs"]:
        s["clearance"] = r2(min(sp.distance(dense(stair_path(d, s, k))).min() for k in range(len(d["levels"]) - 1))); assert s["clearance"] >= .44, f"stairs {s['id']} clearance {s['clearance']}"
    for k in range(len(d["levels"])):
        ok = sp.clear[k] > DRONE_R + .03; lab, _ = ndimage.label(ok)
        seed = d["entry"]["start"][:2] if k == 0 else (d["stairs"][0]["x_down"], stair_path(d, d["stairs"][0], k - 1)[-1][1]); n = lab[sp.ij(*seed)]; assert n > 0, f"floor {k}: start blocked"
        reach = lab == n; foot = ndimage.distance_transform_edt(~reach) * sp.RES <= DRONE_R + .03; foot &= sp.clear[k] > 0
        xs, ys = sp.x0 + (np.arange(sp.shape[0]) + .5) * sp.RES, sp.y0 + (np.arange(sp.shape[1]) + .5) * sp.RES; total = 0
        for c in cells.values():
            if c["floor"] != k: continue
            x0, y0, x1, y1 = c["rect"]; w = np.ix_((xs > x0) & (xs < x1), (ys > y0) & (ys < y1)); a = foot[w].sum() * sp.RES ** 2; c["reachable_m2"] = r2(a); total += a; assert reach[w].sum() * sp.RES ** 2 > .3, f"room {c['id']} cannot be reached"
        truth.append(r2(total))
    d["reachable_m2"] = truth; return sp


# ---------------------------------------------------------------- the hand-made Phase 1 test building
def phase1_building(seed=85):
    """Two floors, corridor, 0.9 m doors, one stairwell, one glass panel, three people. Laid out by hand."""
    B = Building("phase1_test", "hand-made", seed, 2, 3.2, np.random.default_rng(seed)); W, S, c1, D = 15.0, 5.2, 7.2, 13.6; st = []
    plan = [((("office", 0, 5.5), ("meeting", 5.5, 15)), (("storage", 3.3, 8.5), ("ward", 8.5, 15))), ((("lab", 0, 7), ("office", 7, 15)), (("lounge", 3.3, 9.5), ("storage", 9.5, 15)))]
    for k, (south, north) in enumerate(plan):
        cor = B.cell(k, "corridor", 0, S, W, c1); st.append(B.cell(k, "stair", 0, c1, 3.3, D)); B.door(st[-1], cor, 1.0, .5)
        for t, a, b in south: B.door(B.cell(k, t, a, 0, b, S, light="dim" if t == "lab" else "normal"), cor, .9, .35)
        for t, a, b in north: B.door(B.cell(k, t, a, c1, b, D, light="dark" if (t, k) == ("storage", 1) else "normal"), cor, .9, .6)
        if k == 0: B.door(cor, None, 1.3, .5); B.pane(0, 1, S, 11.0, 13.0, .15, 2.3, "panel")
        for x in (2.5, 9.2, 12.5): B.pane(k, 1, 0.0, x - .65, x + .65, .95, 2.15, "window")
    B.stairs_at(st); return complete(B, 3, .8)
