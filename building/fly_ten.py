"""Phase 2 exit check: fly every door and every stairwell of 10 randomly drawn buildings, in the visible simulator.
   python3 fly_ten.py [--again]      Finished buildings are kept and skipped, so it can be stopped and continued. Results: flights/"""
import csv, json, os, random, shutil, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); P1 = HERE + "/../phase1"; out = HERE + "/flights"; names = sorted(r["name"] for r in csv.DictReader(open(HERE + "/worlds/index.csv"))); ten = sorted(random.Random(10).sample(names, 10)); print("drawn:", ten, flush=True)
if "--again" in sys.argv: shutil.rmtree(out)
os.makedirs(out, exist_ok=True)
for n in ten:
    f = f"{out}/{n}.json"
    if os.path.exists(f): continue
    for attempt in (1, 2):       # a second try only if the first one failed; both results are kept
        subprocess.run([P1 + "/stop.sh"]); log = P1 + "/logs/sim.log"; truth = P1 + "/logs/truth.csv"; [os.remove(x) for x in (log, truth) if os.path.exists(x)]; t = time.time()
        sim = subprocess.Popen([P1 + "/start.sh", "x500", "--building", f"{HERE}/worlds/{n}.json"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL, start_new_session=True)
        while time.time() - t < 180 and not (os.path.exists(log) and b"DRONE_READY" in open(log, "rb").read()): time.sleep(1)
        time.sleep(15); r = f"{out}/{n}_try{attempt}.json"; print(time.strftime("%H:%M"), n, "try", attempt, flush=True)
        try: subprocess.run([sys.executable, "-W", "ignore", HERE + "/fly_building.py", f"{HERE}/worlds/{n}.json", "--out", r], stdout=open(f"{out}/{n}_try{attempt}.log", "w"), stderr=subprocess.STDOUT, timeout=5400)
        except subprocess.TimeoutExpired: pass
        res = json.load(open(r)) if os.path.exists(r) else dict(name=n, ok=False, error="no result" if os.path.exists(truth) else "simulator did not start"); res["try"] = attempt
        if os.path.exists(truth): shutil.copy(truth, f"{out}/{n}_path.csv"); subprocess.run([sys.executable, "-W", "ignore", HERE + "/draw_plan.py", f"{HERE}/worlds/{n}.json", f"{out}/{n}_path.png", f"{out}/{n}_path.csv"], stderr=subprocess.DEVNULL)
        print(time.strftime("%H:%M"), {k: res.get(k) for k in ("name", "ok", "doors", "doors_total", "stairs_total", "smallest_gap_m", "flight_s", "real_time_factor", "landed", "error", "where")}, flush=True); json.dump(res, open(f if res["ok"] or attempt == 2 else r, "w"), indent=1)
        if res["ok"]: break
subprocess.run([P1 + "/stop.sh"]); R = [json.load(open(f"{out}/{n}.json")) for n in ten]; print("PHASE 2 EXIT CHECK:", sum(r["ok"] for r in R), "of 10 buildings passed")
