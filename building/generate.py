"""Make all buildings of dataset.yaml: JSON (ground truth), USD (3D scene) and a floor plan picture.   python3 generate.py [name ...]"""
import collections, hashlib, json, os, subprocess, sys, warnings
warnings.filterwarnings("ignore")
from concurrent.futures import ProcessPoolExecutor
import yaml
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import layout as L

def jobs():
    for split, c in yaml.safe_load(open(HERE + "/dataset.yaml")).items():
        n = c["count"]; new = c.get("unseen", dict(count=0))
        for i in range(n): yield f"{split}_{i:02d}", split, new["style"] if i >= n - new["count"] else c["styles"][i % len(c["styles"])], c["first_seed"] + i

def make(job):
    """Try layouts from this seed until one obeys every hard rule (the attempt number is also fixed by the seed) and has a flyable tour."""
    import draw_plan, route
    name, split, style, seed = job; why = []
    for attempt in range(20):
        try: d = L.generate(name, style, seed, attempt); d["split"] = split; _, d["tour"] = route.Planner(d).tour(); break
        except AssertionError as e: why.append(str(e))
    else: raise RuntimeError(f"{name}: {why}")
    d["rejected"] = why; s = json.dumps(d); os.makedirs(HERE + "/worlds", exist_ok=True); open(f"{HERE}/worlds/{name}.json", "w").write(s); draw_plan.draw(d, f"{HERE}/worlds/{name}.png"); return name, d, hashlib.sha256(s.encode()).hexdigest()[:16]

if __name__ == "__main__":
    todo = [j for j in jobs() if len(sys.argv) < 2 or j[0] in sys.argv[1:]]
    with ProcessPoolExecutor(6) as ex: out = list(ex.map(make, todo))
    subprocess.run([HERE + "/usdpy.sh", HERE + "/make_usd.py", *[f"{HERE}/worlds/{n}.json" for n, _, _ in out]], check=True, stdout=subprocess.DEVNULL)
    if len(sys.argv) < 2:
        import csv
        with open(HERE + "/worlds/index.csv", "w", newline="") as f:
            w = csv.writer(f); w.writerow(["name", "split", "style", "seed", "width_m", "depth_m", "floor_height", "rooms", "doors", "stairwells", "people", "partly_hidden", "dark_rooms", "reachable_m2", "tour_min", "rejected", "sha"])
            for n, d, h in out: fp = d["footprint"]; rooms = [c for c in d["cells"] if c["type"] not in ("corridor", "stair", "lobby")]; w.writerow([n, d["split"], d["style"], d["seed"], fp[2], fp[3], d["floor_height"], len(rooms), len(d["doors"]), len(d["stairs"]), len(d["people"]), sum(p["partly_hidden"] for p in d["people"]), sum(c["light"] == "dark" for c in rooms), round(sum(d["reachable_m2"])), d["tour"]["minutes"], len(d["rejected"]), h])
    ds = [d for _, d, _ in out]; cnt = lambda it: dict(collections.Counter(it)); print(len(ds), "buildings", cnt(d["split"] for d in ds), cnt((d["split"], d["style"]) for d in ds)); print("poses", cnt(p["pose"] for d in ds for p in d["people"]), "partly hidden", sum(p["partly_hidden"] for d in ds for p in d["people"]), "of", sum(len(d["people"]) for d in ds), "| people per building", sorted(cnt(len(d["people"]) for d in ds).items()))
    print("door widths", cnt(q["width"] for d in ds for q in d["doors"]), "| smallest door clearance", min(q["clearance"] for d in ds for q in d["doors"]), "| stairs", min(s["clearance"] for d in ds for s in d["stairs"]), "| stairwells", cnt(len(d["stairs"]) for d in ds)); print("rejected layouts:", sum(len(d["rejected"]) for d in ds), cnt(w[:28] for d in ds for w in d["rejected"])); print("light", cnt(c["light"] for d in ds for c in d["cells"] if c["type"] != "stair"))
