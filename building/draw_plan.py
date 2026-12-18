"""Draw a building's floor plans.   python3 draw_plan.py building.json out.png [path.csv]"""
import csv, json, sys
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
ROOM = dict(corridor="#f3efe4", lobby="#f3efe4", open="#eef3e6", stair="#dfe3ea", office="#e8eef7", meeting="#f7ecdf", storage="#ececec", ward="#f8e6ea", lounge="#efe7f6", lab="#e2f3f1")
LIGHT = dict(bright=0, normal=0, dim=.18, dark=.45)
POSE = dict(standing="#d62728", sitting="#ff7f0e", lying="#9467bd", crouching="#1f77b4")

def draw(d, out, path=None):
    n = len(d["levels"]); X0, Y0, X1, Y1 = d["footprint"]; cols = 2 if n > 1 else 1; rows = -(-n // cols); fig, ax = plt.subplots(rows, cols, figsize=(9 * cols, 9 * cols / 2 * rows * (Y1 - Y0 + 3) / (X1 - X0 + 5) * 2 / cols + 1), squeeze=False)
    for a in ax.ravel()[n:]: a.axis("off")
    for k in range(n):
        a = ax.ravel()[k]; a.set_title(f"{d['name']}  floor {k}  ({d['style']}, reachable {d['reachable_m2'][k]:.0f} m²)", fontsize=10); a.set_aspect("equal"); a.set_xlim(X0 - 4, X1 + 1); a.set_ylim(Y0 - 1, Y1 + 1)
        for c in (c for c in d["cells"] if c["floor"] == k):
            x0, y0, x1, y1 = c["rect"]; a.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color=ROOM[c["type"]])); a.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color="#223", alpha=LIGHT[c["light"]], lw=0)); a.text((x0 + x1) / 2, y1 - .55, c["type"], ha="center", fontsize=7, color="#555")
        for b in d["boxes"]:
            if b["floor"] != k or b["kind"] in ("slab", "ground", "frame", "person") or (b["kind"] == "wall" and b["lo"][2] > d["levels"][k] + 1.5): continue
            col = dict(wall="#333", glass="#39c", stair="#b9bfca", rail="#667", furniture="#c9a36b")[b["kind"]]; a.add_patch(Rectangle(b["lo"][:2], b["hi"][0] - b["lo"][0], b["hi"][1] - b["lo"][1], color=col, lw=0 if b["kind"] != "glass" else 1.5, alpha=.75 if b["kind"] == "furniture" else 1))
        for p in (p for p in d["people"] if p["floor"] == k): a.plot(p["x"], p["y"], "o", color=POSE[p["pose"]], ms=9, mec="k"); a.text(p["x"] + .3, p["y"] + .3, p["pose"] + (" (hidden)" if p["partly_hidden"] else ""), fontsize=7, color=POSE[p["pose"]])
        if k == 0: a.plot(*d["entry"]["start"][:2], "g^", ms=10); a.plot(*d["antenna"][:2] if d["antenna"][0] > X0 - 4 else (X0 - 3.8, d["antenna"][1]), "kv", ms=8)
        if path is not None:
            z = d["levels"][k]; P = [(float(r["x_east"]), float(r["y_north"])) if z - .1 <= float(r["z_up"]) < z + d["floor_height"] - .1 else (float("nan"),) * 2 for r in path]; a.plot(*zip(*P), "-", color="#0a7", lw=1)
    fig.tight_layout(); fig.savefig(out, dpi=70); plt.close(fig)

if __name__ == "__main__": draw(json.load(open(sys.argv[1])), sys.argv[2], list(csv.DictReader(open(sys.argv[3]))) if len(sys.argv) > 3 else None)
