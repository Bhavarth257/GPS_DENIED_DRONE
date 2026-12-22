"""Score the person tracker: are the people it found where the people really are?   python3 score_people.py runs/person/val_04.json [more.json ...]

Each person found is paired with the nearest real person on the same floor (at most MATCH away; one real person per found person).
  error      how far the found position is from the real one, sideways (the gate: median under 0.5 m)
  found      real people paired with a found person, out of all real people
  missed     real people with no found person (never seen, or seen fewer than 3 times)
  false      found people with no real person nearby: something that is not a person, or one person counted twice
Two columns: with our own position (what the real drone would report) and with the true position (the camera alone).
--retrack re-runs the tracker on the saved sightings, so tracker settings can be tried without flying again.
--relocate old|top|biggest places every sighting again from the depth saved in each box (person_node.py writes NAME_boxes.npy),
  with that rule of person_finder.locate, then re-runs the tracker: locate rules can be tried without flying again."""
import argparse, json, os
import numpy as np
from scipy.optimize import linear_sum_assignment
import person_finder as PF
HERE = os.path.dirname(os.path.abspath(__file__)); MATCH = 2.0


def relocate(path, sightings, mode):
    """Place every sighting again from its saved depth patch, with locate rule `mode`."""
    from scipy.spatial.transform import Rotation
    PF.LOCATE_MODE = mode; out = [dict(s) for s in sightings]
    for s in out: s.pop("own", None); s.pop("true", None)
    for p in np.load(path.replace(".json", "_boxes.npy"), allow_pickle=True):
        depth = np.zeros((PF.H, PF.W)); (x1, y1), z = p["at"], p["depth"] / 1000.0; depth[y1:y1 + z.shape[0], x1:x1 + z.shape[1]] = z; s = out[p["i"]]
        for key, pose, level in (("own", p["own"], p["level"]), ("true", p["true"], p["true_level"])):
            if pose is None: continue
            r, _ = PF.locate(np.array(s["box"] + [s["conf"]]), depth, np.asarray(pose[0]), Rotation.from_quat(pose[1]), level)
            if r: s[key] = r["xy"].tolist()
    return out


def retrack(sightings, key):
    tr = PF.Tracker()
    for s in sightings:
        if key in s: tr.add(s["floor"], np.array(s[key]), s["conf"], s["t"])
    return tr.result()


def match(found, truth):
    rows = []
    for f in sorted({p["floor"] for p in truth} | {p["floor"] for p in found}):
        A = [p for p in found if p["floor"] == f]; B = [p for p in truth if p["floor"] == f]
        if not A or not B: rows += [(a, None, None) for a in A] + [(None, b, None) for b in B]; continue
        D = np.array([[np.hypot(a["x"] - b["x"], a["y"] - b["y"]) for b in B] for a in A]); i, j = linear_sum_assignment(D)
        pair = {(x, y) for x, y in zip(i, j) if D[x, y] < MATCH}
        rows += [(A[x], B[y], D[x, y]) for x, y in pair]
        rows += [(a, None, None) for x, a in enumerate(A) if all(x != p[0] for p in pair)]
        rows += [(None, b, None) for y, b in enumerate(B) if all(y != p[1] for p in pair)]
    return rows


def score(path, again, mode=None):
    r = json.load(open(path))
    if mode: r["sightings"] = relocate(path, r["sightings"], mode); again = True
    d = json.load(open(f"{HERE}/../building/worlds/{r['building']}.json")); truth = d["people"]
    print(f"\n{r['building']}: {len(truth)} people in the building, {r['pictures']} pictures, YOLO {r['yolo_ms']:.0f} ms each, {len(r['sightings'])} boxes")
    out = {}
    for key, label in (("own", "own position"), ("true", "true position")):
        found = retrack(r["sightings"], key) if again else r[key]; rows = match(found, truth)
        err = [e for a, b, e in rows if a and b]; out[key] = err
        print(f"  with {label}: found {len(err)}/{len(truth)}, false {sum(1 for a, b, e in rows if a and not b)}, "
              + (f"error median {np.median(err):.2f} m, worst {max(err):.2f} m" if err else "nothing found"))
        if key == "own":
            for a, b, e in sorted(rows, key=lambda x: (x[1] or x[0])["floor"]):
                if b: print(f"    {b['id']:4s} floor {b['floor']} {b['pose']:9s} {'partly hidden' if b['partly_hidden'] else 'in the open':13s} "
                            + (f"found, {e:.2f} m off, {a['sightings']} views" if a else "MISSED"))
                else: print(f"    FALSE floor {a['floor']} at x {a['x']:.2f}, y {a['y']:.2f}, {a['sightings']} views, best {a['best_conf']:.2f}")
    return out, len(truth)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("runs", nargs="+"); ap.add_argument("--retrack", action="store_true"); ap.add_argument("--relocate", choices=["old", "top", "upright", "biggest"]); a = ap.parse_args()
    allerr, people = {"own": [], "true": []}, 0
    for p in a.runs:
        o, n = score(p, a.retrack, a.relocate); people += n
        for k in o: allerr[k] += o[k]
    e = allerr["own"]
    if e:
        print(f"\nAll: found {len(e)}/{people}. Median error with own position {np.median(e):.2f} m, with true position {np.median(allerr['true'] or [np.nan]):.2f} m")
        print("PASS" if np.median(e) < 0.5 else "FAIL", "(gate: median person error under 0.5 m)")
