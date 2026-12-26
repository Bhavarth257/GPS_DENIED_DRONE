"""Collect expert demonstrations: for each building, search some floors through the command center, recording everything.
   python3 run_demos.py train_00 train_01 ... [--floors 0 1] [--seed 0] [--again] [--out demos]
   python3 run_demos.py train_00:2 train_01:3 ...        this floor in this building (instead of --floors)

Needs the command center running (phase3/gcs/server.py, http://localhost:8080). One flight = one floor, with a fresh start of the
simulator, because repeated take-offs at the entrance make the drone swing sideways (issues_faced.md #47). Each flight says a
search command (a random phrasing) and either
  - lets it finish, then says a go-home command (the search ends at the entrance, so this is a short landing), or
  - (half the time, --interrupt) says go home after a random number of rooms, so going home is a real flight.
Each command becomes one episode in demos/ (demo_recorder.py). One line per episode goes to demos/runs.jsonl.
A flight that fails is tried once more. Finished flights are listed in demos/flights.jsonl and skipped the next time (--again: fly them
again), so the collection can be stopped and continued. Before each flight it waits until no other program is using the GPU.
Validation buildings are never used for training: record them with --out demos_val.
The simulator window stays visible: do not close it during a flight. Stop with Ctrl+C (the stack is stopped, the recorder saves what it has)."""
import argparse, asyncio, json, os, random, signal, subprocess, sys, time
import aiohttp

HERE = os.path.dirname(os.path.abspath(__file__)); WORLDS = f"{HERE}/../building/worlds"; OUT = f"{HERE}/demos"       # --out changes OUT
ORD = ["ground", "first", "second", "third", "fourth"]; NUM = ["zero", "one", "two", "three", "four"]; NTH = ["0th", "1st", "2nd", "3rd", "4th"]
SEARCH = ["search floor {n}", "search the {o} floor", "look for people on floor {w}", "check floor {n} for people",
          "find everyone on the {t} floor", "sweep floor {n}", "search level {n}", "scan the {o} floor for people"]
HOME = ["go home", "come back and land", "return home", "fly back to the start and land"]
SEARCH_LIMIT_S, HOME_LIMIT_S, SILENT_S = 5400, 1800, 300              # real seconds; SILENT_S: no position from the simulator for this long = it is dead


def phrase(k, rng):
    t = rng.choice(SEARCH if k > 0 else SEARCH + ["search the ground floor", "look for people on the ground floor"])
    if k == 0 and "{t}" in t: t = "search floor {n}"     # "0th floor" is not something people say
    return t.format(n=k, o=ORD[k], w=NUM[k], t=NTH[k])


def gpu_users(big_mb=300):
    """Programs computing on the GPU with real memory. Asked while our own stack is stopped, so these belong to someone else."""
    r = subprocess.run(["nvidia-smi", "--query-compute-apps=pid,name,used_memory", "--format=csv,noheader,nounits"], capture_output=True, text=True)
    rows = [x.rsplit(", ", 1) for x in r.stdout.strip().splitlines()]; return "; ".join(w for w, mb in rows if not mb.isdigit() or int(mb) > big_mb)


async def flight(b, k, rng, log, interrupt):
    """Start everything, search floor k of building b, come home, stop everything. True when it all went well."""
    rec = subprocess.Popen([sys.executable, "-u", f"{HERE}/demo_recorder.py", f"{WORLDS}/{b}.json", "--out", OUT],
                           stdout=open(f"{OUT}/recorder_{b}_f{k}.log", "w"), stderr=subprocess.STDOUT)
    try:
        async with aiohttp.ClientSession() as s, s.ws_connect("http://localhost:8080/ws", max_msg_size=0) as ws:
            st = {"status": None, "heard": 0, "beat": 0, "events": [], "stack": None}
            async def reader():
                async for m in ws:
                    if m.type != aiohttp.WSMsgType.TEXT: continue
                    d = json.loads(m.data)
                    if d["type"] == "status": st["status"] = d["data"]; st["heard"] = time.time()
                    elif d["type"] == "truth": st["beat"] = time.time()          # straight from the simulator; the status comes by radio, silent for 15 min on floor 4 (issue 59)
                    elif d["type"] == "stack": st["stack"] = d["data"]
                    elif d["type"] == "event":
                        st["events"].append(d["data"])
                        if d["data"]["kind"] not in ("look", "command", "operator", "info"): log(f"  [{d['data']['kind']}] {d['data']['text']}")
            reading = asyncio.ensure_future(reader()); send = lambda o: ws.send_str(json.dumps(o)); await asyncio.sleep(2)
            async def wait(cond, limit):
                t = time.time(); dead = lambda: st["stack"] and st["stack"]["state"] == "running" and not st["stack"]["alive"]["commander"]
                while not cond():
                    if time.time() - t > limit or time.time() - max(t, st["beat"]) > SILENT_S or dead(): return False
                    await asyncio.sleep(1)
                return True
            if st["stack"] and st["stack"]["state"] != "stopped":
                await send(dict(type="stop")); await wait(lambda: st["stack"]["state"] == "stopped", 120)
            if (who := gpu_users()): log(f"waiting: the GPU is used by {who}")
            while gpu_users(): await asyncio.sleep(60)
            t0 = time.time(); await send(dict(type="start", building=b)); log(f"{b}: starting the stack")
            if not await wait(lambda: st["heard"] > t0 + 5 and st["stack"]["state"] == "running", 400): log(f"{b}: stack did not come up"); return False
            await asyncio.sleep(10)
            if any(e["text"].startswith("The VLA flies searches") for e in st["events"]): sys.exit("The command center runs with the VLA as pilot: demonstrations need the expert. Start it without COMMANDER=...")
            SEARCHED, LANDED = ("Finished searching", "The search stopped at step"), ("Landed.",)
            async def say(k, text, done, limit):
                """Say one command and wait for one of the `done` events. Returns the end text, or None after an error (then it lands)."""
                n0 = len(st["events"]); t1 = time.time(); await send(dict(type="command", text=text)); log(f"{b}: said '{text}'")
                hit = lambda e: any(e["text"].startswith(x) or x in e["text"] for x in done) or e["kind"] == "error"
                over = lambda: [e for e in st["events"][n0:] if hit(e)]
                ok = await wait(lambda: bool(over()), limit); e = over(); end = e[0]["text"] if e else "timed out"
                log(f"{b}: '{text}' -> {end} ({(time.time() - t1) / 60:.0f} min)")
                with open(f"{OUT}/runs.jsonl", "a") as f: f.write(json.dumps(dict(building=b, floor=k, text=text, end=end, minutes=round((time.time() - t1) / 60, 1), at=time.strftime("%m-%d %H:%M"))) + "\n")
                if not ok or e[0]["kind"] == "error":                            # something went wrong: get it on the ground and end this flight
                    await send(dict(type="command", text="land")); await wait(lambda: st["status"] and st["status"]["mode"] == "on ground", 300); return None
                await asyncio.sleep(5); return end
            def looks():                                                         # look spots of the search just started, from "... N steps, M look spots, ..."
                m = [e["text"] for e in st["events"] if e["kind"] == "search"]
                return int(m[-1].split(" look spots")[0].split()[-1]) if m and " look spots" in m[-1] else 0
            if rng.random() < interrupt:                                         # stopped partway: a real flight home
                n0 = len(st["events"]); text = phrase(k, rng); new = lambda *kinds: [e for e in st["events"][n0:] if e["kind"] in kinds]
                await send(dict(type="command", text=text)); log(f"{b}: said '{text}' (will call it home partway)")
                if not await wait(lambda: new("search", "error"), 180) or new("error"): log(f"{b}: the search did not start"); return False
                rooms = rng.randint(1, max(1, looks() - 1)); log(f"{b}:   going home after look {rooms} of {looks()}")
                if not await wait(lambda: len(new("look")) >= rooms or new("done", "error"), SEARCH_LIMIT_S): log(f"{b}: search timed out"); return False
                await asyncio.sleep(rng.uniform(5, 40))                          # stop somewhere after that look, not always at the look spot
                with open(f"{OUT}/runs.jsonl", "a") as f: f.write(json.dumps(dict(building=b, floor=k, text=text, end=f"stopped after look {rooms}", at=time.strftime("%m-%d %H:%M"))) + "\n")
                if new("error"): log(f"{b}: the search failed"); return False
            else:
                if (end := await say(k, phrase(k, rng), SEARCHED, SEARCH_LIMIT_S)) is None: return False
                if "The search stopped at step" in end: return True              # battery landing: on the ground at home already
            ok = await say(k, rng.choice(HOME), LANDED, HOME_LIMIT_S) is not None; reading.cancel(); return ok
    finally:
        async with aiohttp.ClientSession() as s, s.ws_connect("http://localhost:8080/ws", max_msg_size=0) as ws:
            await ws.send_str(json.dumps(dict(type="stop"))); await asyncio.sleep(20)
        rec.send_signal(signal.SIGINT); rec.wait(30); log(f"{b}: stack stopped, recorder closed")


def wanted(buildings, floors):
    """"train_00" -> every floor of --floors; "train_00:2" -> only floor 2."""
    return [(b, k) for x in buildings for b, _, f in [x.partition(":")] for k in ([int(f)] if f else floors)]


async def main(a):
    os.makedirs(OUT, exist_ok=True); out = open(f"{OUT}/run_demos.log", "a")
    def log(*x): line = time.strftime("%H:%M:%S ") + " ".join(map(str, x)); print(line, flush=True); out.write(line + "\n"); out.flush()
    done = f"{OUT}/flights.jsonl"; old = [] if a.again or not os.path.exists(done) else [json.loads(x) for x in open(done)]; old = {(x["building"], x["floor"]) for x in old if x["ok"]}
    want = wanted(a.buildings, a.floors); todo = [x for x in want if x not in old]; log(f"{len(todo)} flights to do, {len(want) - len(todo)} already done"); bad = []
    for i, (b, k) in enumerate(todo, 1):
        for n in (1, 2):
            t = time.time(); log(f"--- flight {i}/{len(todo)}: {b} floor {k}" + (" (second try)" if n == 2 else ""))
            try: ok = bool(await flight(b, k, random.Random(f"{a.seed}-{b}-{k}-{n}"), log, a.interrupt))
            except (aiohttp.ClientError, ConnectionError, subprocess.TimeoutExpired) as x: ok = False; log(f"{b}: {type(x).__name__}: {x}")
            with open(done, "a") as f: f.write(json.dumps(dict(building=b, floor=k, ok=ok, attempt=n, minutes=round((time.time() - t) / 60, 1), at=time.strftime("%m-%d %H:%M"))) + "\n")
            if ok: break
        else: bad.append(f"{b} floor {k}")
    if bad: log("failed twice: " + ", ".join(bad))
    log("all done")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("buildings", nargs="+"); ap.add_argument("--floors", type=int, nargs="+", default=[0, 1]); ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--interrupt", type=float, default=0.5, help="share of searches called home partway"); ap.add_argument("--again", action="store_true", help="fly finished flights again")
    ap.add_argument("--out", default=OUT, help="folder for the recordings; use demos_val for validation buildings"); a = ap.parse_args(); OUT = os.path.abspath(a.out)
    if os.path.basename(OUT) == "demos" and any(not b.startswith("train_") for b in a.buildings): ap.error("demos/ is for training buildings only: use --out demos_val")
    asyncio.run(main(a))
