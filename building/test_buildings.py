"""Checks the 55 finished files, not the generator's own claims.   PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q test_buildings.py"""
import csv, hashlib, json, os
import numpy as np, pytest
from scipy import ndimage
import layout as L
W = os.path.dirname(os.path.abspath(__file__)) + "/worlds/"; IDX = list(csv.DictReader(open(W + "index.csv"))); D = {r["name"]: json.load(open(W + r["name"] + ".json")) for r in IDX}; each = pytest.mark.parametrize("n", sorted(D))

def test_split(): c = [r["split"] for r in IDX]; assert (c.count("train"), c.count("val"), c.count("test")) == (40, 5, 10)
def test_unseen_style_only_in_test(): assert {r["split"] for r in IDX if r["style"] == "ring"} == {"test"} and sum(r["style"] == "ring" for r in IDX) == 2
def test_no_seed_or_building_twice(): assert len({r["seed"] for r in IDX}) == 55 and len({json.dumps([c["rect"] for c in d["cells"]]) for d in D.values()}) == 55
@each
def test_file_unchanged(n): assert hashlib.sha256(open(W + n + ".json").read().encode()).hexdigest()[:16] == next(r["sha"] for r in IDX if r["name"] == n) and os.path.getsize(W + n + ".usd") > 1e5
@each
def test_plan_numbers(n):
    d = D[n]; assert len(d["levels"]) == 5 and 3 <= len(d["people"]) <= 10 and 1 <= len(d["stairs"]) <= 2 and all(q["width"] >= .9 for q in d["doors"]) and all(s["flight_width"] >= 1.3 for s in d["stairs"])
@each
def test_rooms_tile_the_floor(n):
    d = D[n]; X0, Y0, X1, Y1 = d["footprint"]
    for k in range(5): assert abs(sum((c["rect"][2] - c["rect"][0]) * (c["rect"][3] - c["rect"][1]) for c in d["cells"] if c["floor"] == k) - (X1 - X0) * (Y1 - Y0)) < .5
@each
def test_every_room_reachable_in_3d(n):
    """Flood fill of the whole building in 3D (10 cm cubes, drone as a 0.6 m wide, 0.3 m high block), starting outside: independent of the generator's 2D check."""
    d = D[n]; h = .1; X0, Y0, X1, Y1 = d["footprint"]; o = np.array([X0 - 4, Y0 - 1, 0]); top = d["levels"][-1] + d["floor_height"] + .3; free = np.ones((np.array([X1 + 1, Y1 + 1, top]) - o + .5).astype(int) * 0 + np.ceil((np.array([X1 + 1, Y1 + 1, top]) - o) / h).astype(int), bool); g = np.array([.30, .30, .15])
    for b in d["boxes"]: i = np.clip(np.floor((np.array(b["lo"]) - g - o) / h + .5).astype(int), 0, None); j = np.clip(np.floor((np.array(b["hi"]) + g - o) / h + .5).astype(int), 0, None); free[i[0]:j[0], i[1]:j[1], i[2]:j[2]] = False
    s = np.array([*d["entry"]["start"][:2], 1.0]); free[..., -3:] = False; free[..., int(3.0 / h):][: int(3.8 / h)] = False; lab, _ = ndimage.label(free); home = lab[tuple(((s - o) / h).astype(int))]; assert home
    for c in d["cells"]:
        x0, y0, x1, y1 = c["rect"]; z = d["levels"][c["floor"]]; a = ((np.array([x0 + .3, y0 + .3, z + .8]) - o) / h).astype(int); b = ((np.array([x1 - .3, y1 - .3, z + 1.8]) - o) / h).astype(int); assert (lab[a[0]:b[0], a[1]:b[1], a[2]:b[2]] == home).any(), c["id"]
@each
def test_people(n):
    d = D[n]; B = [b for b in d["boxes"] if b["kind"] in ("wall", "stair", "rail")]
    for p in d["people"]:
        c = next(c for c in d["cells"] if c["id"] == p["cell"]); assert c["rect"][0] < p["x"] < c["rect"][2] and c["rect"][1] < p["y"] < c["rect"][3] and p["z"] == d["levels"][p["floor"]] and p["best_view"] >= .4 and p["partly_hidden"] == (p["visible_from_door"] < .6)
        q = next(b for b in d["boxes"] if b["item"] == p["id"]); assert not any(all(q["lo"][i] + .06 < b["hi"][i] and b["lo"][i] + .06 < q["hi"][i] for i in range(3)) for b in B), p["id"]
