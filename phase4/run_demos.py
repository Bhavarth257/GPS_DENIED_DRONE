"""Collect expert demonstrations: for each building, search some floors one by one through the command center, recording everything.
   python3 run_demos.py train_00 train_01 ... [--floors 0 1] [--seed 0]

Needs the command center running (phase3/gcs/server.py, http://localhost:8080). For each building it starts demo_recorder.py,
starts the stack, then for each floor says a search command (a random phrasing) and either
  - lets it finish, then says a go-home command (the search ends at the entrance, so this is a short landing), or
  - (half the time, --interrupt) says go home after a random number of rooms, so going home is a real flight; then "resume"
    (flies back to where it stopped and finishes the floor), then "land".
Then it stops the stack and the recorder.
Each command becomes one episode in demos/ (demo_recorder.py). One line per episode goes to demos/runs.jsonl.
The simulator window stays visible; stop with Ctrl+C (the stack is stopped and the recorder saves what it has)."""
import argparse, asyncio, json, os, random, signal, subprocess, sys, time
import aiohttp

HERE = os.path.dirname(os.path.abspath(__file__)); WORLDS = f"{HERE}/../building/worlds"
ORD = ["ground", "first", "second", "third", "fourth"]; NUM = ["zero", "one", "two", "three", "four"]; NTH = ["0th", "1st", "2nd", "3rd", "4th"]
SEARCH = ["search floor {n}", "search the {o} floor", "look for people on floor {w}", "check floor {n} for people",
          "find everyone on the {t} floor", "sweep floor {n}", "search level {n}", "scan the {o} floor for people"]
HOME = ["go home", "come back and land", "return home", "fly back to the start and land"]
RESUME = ["resume", "resume the search", "continue the search", "carry on searching", "keep going"]
SEARCH_LIMIT_S, HOME_LIMIT_S = 3 * 3600, 1800          # real seconds


def phrase(k, rng):
    t = rng.choice(SEARCH if k > 0 else SEARCH + ["search the ground floor", "look for people on the ground floor"])
    if k == 0 and "{t}" in t: t = "search floor {n}"     # "0th floor" is not something people say
    return t.format(n=k, o=ORD[k], w=NUM[k], t=NTH[k])


async def building(b, floors, rng, log, interrupt):
    rec = subprocess.Popen([sys.executable, "-u", f"{HERE}/demo_recorder.py", f"{WORLDS}/{b}.json", "--out", f"{HERE}/demos"],
                           stdout=open(f"{HERE}/demos/recorder_{b}.log", "w"), stderr=subprocess.STDOUT)
    try:
        async with aiohttp.ClientSession() as s, s.ws_connect("http://localhost:8080/ws", max_msg_size=0) as ws:
            st = {"status": None, "heard": 0, "events": [], "stack": None}
            async def reader():
                async for m in ws:
                    if m.type != aiohttp.WSMsgType.TEXT: continue
                    d = json.loads(m.data)
                    if d["type"] == "status": st["status"] = d["data"]; st["heard"] = time.time()
                    elif d["type"] == "stack": st["stack"] = d["data"]
                    elif d["type"] == "event":
                        st["events"].append(d["data"])
                        if d["data"]["kind"] not in ("look", "command", "operator", "info"): log(f"  [{d['data']['kind']}] {d['data']['text']}")
            task = asyncio.ensure_future(reader()); send = lambda o: ws.send_str(json.dumps(o)); await asyncio.sleep(2)
            async def wait(cond, limit):
                t = time.time()
                while not cond():
                    if time.time() - t > limit: return False
                    await asyncio.sleep(1)
                return True
            if st["stack"] and st["stack"]["state"] != "stopped":
                await send(dict(type="stop")); await wait(lambda: st["stack"]["state"] == "stopped", 120)
            t0 = time.time(); await send(dict(type="start", building=b)); log(f"{b}: starting the stack")
            if not await wait(lambda: st["heard"] > t0 + 5 and st["stack"]["state"] == "running", 400): log(f"{b}: stack did not come up"); return
            await asyncio.sleep(10)
            SEARCHED, LANDED = ("Finished searching", "The search stopped at step"), ("Landed.",)
            async def say(k, text, done, limit):
                """Say one command and wait for one of the `done` events. Returns the end text, or None after an error (then it lands)."""
                n0 = len(st["events"]); t1 = time.time(); await send(dict(type="command", text=text)); log(f"{b}: said '{text}'")
                hit = lambda e: any(e["text"].startswith(x) or x in e["text"] for x in done) or e["kind"] == "error"
                over = lambda: [e for e in st["events"][n0:] if hit(e)]
                ok = await wait(lambda: bool(over()), limit); e = over(); end = e[0]["text"] if e else "timed out"
                log(f"{b}: '{text}' -> {end} ({(time.time() - t1) / 60:.0f} min)")
                with open(f"{HERE}/demos/runs.jsonl", "a") as f: f.write(json.dumps(dict(building=b, floor=k, text=text, end=end, minutes=round((time.time() - t1) / 60, 1), at=time.strftime("%m-%d %H:%M"))) + "\n")
                if not ok or e[0]["kind"] == "error":                            # something went wrong: get it on the ground and leave this building
                    await send(dict(type="command", text="land")); await wait(lambda: st["status"] and st["status"]["mode"] == "on ground", 300); return None
                await asyncio.sleep(5); return end
            def looks():                                                         # look spots of the search just started, from "... N steps, M look spots, ..."
                m = [e["text"] for e in st["events"] if e["kind"] == "search"]
                return int(m[-1].split(" look spots")[0].split()[-1]) if m and " look spots" in m[-1] else 0
            for k in floors:
                if rng.random() < interrupt:                                     # stopped partway: a real flight home, then resume
                    n0 = len(st["events"]); text = phrase(k, rng)
                    await send(dict(type="command", text=text)); log(f"{b}: said '{text}' (will call it home partway)")
                    if not await wait(lambda: any(e["kind"] == "search" for e in st["events"][n0:]), 120): log(f"{b}: the search did not start"); return
                    rooms = rng.randint(1, max(1, looks() - 1)); log(f"{b}:   going home after room {rooms} of {looks()}")
                    if not await wait(lambda: sum(e["kind"] == "look" for e in st["events"][n0:]) >= rooms or any(e["kind"] in ("done", "error") for e in st["events"][n0:]), SEARCH_LIMIT_S): log(f"{b}: search timed out"); return
                    await asyncio.sleep(rng.uniform(5, 40))                      # stop somewhere after that room, not always at the look spot
                    with open(f"{HERE}/demos/runs.jsonl", "a") as f: f.write(json.dumps(dict(building=b, floor=k, text=text, end=f"stopped after room {rooms}", at=time.strftime("%m-%d %H:%M"))) + "\n")
                    if any(e["kind"] == "error" for e in st["events"][n0:]): return
                    if (end := await say(k, rng.choice(HOME), LANDED, HOME_LIMIT_S)) is None: return
                    if (end := await say(k, rng.choice(RESUME), SEARCHED, SEARCH_LIMIT_S)) is None: return
                    if "The search stopped at step" in end: continue                 # battery landing: on the ground at home already
                    if await say(k, "land", LANDED, HOME_LIMIT_S) is None: return
                else:
                    if (end := await say(k, phrase(k, rng), SEARCHED, SEARCH_LIMIT_S)) is None: return
                    if "The search stopped at step" in end: continue
                    if await say(k, rng.choice(HOME), LANDED, HOME_LIMIT_S) is None: return
            task.cancel()
    finally:
        async with aiohttp.ClientSession() as s, s.ws_connect("http://localhost:8080/ws", max_msg_size=0) as ws:
            await ws.send_str(json.dumps(dict(type="stop"))); await asyncio.sleep(20)
        rec.send_signal(signal.SIGINT); rec.wait(30); log(f"{b}: stack stopped, recorder closed")


async def main(a):
    rng = random.Random(a.seed); os.makedirs(f"{HERE}/demos", exist_ok=True); out = open(f"{HERE}/demos/run_demos.log", "a")
    def log(*x): line = time.strftime("%H:%M:%S ") + " ".join(map(str, x)); print(line, flush=True); out.write(line + "\n"); out.flush()
    for b in a.buildings: await building(b, a.floors, rng, log, a.interrupt)
    log("all done")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("buildings", nargs="+"); ap.add_argument("--floors", type=int, nargs="+", default=[0, 1]); ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--interrupt", type=float, default=0.5, help="share of searches called home partway (then resumed)")
    asyncio.run(main(ap.parse_args()))
