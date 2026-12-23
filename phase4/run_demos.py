"""Collect expert demonstrations: for each building, search some floors one by one through the command center, recording everything.
   python3 run_demos.py train_00 train_01 ... [--floors 0 1] [--seed 0]

Needs the command center running (phase3/gcs/server.py, http://localhost:8080). For each building it:
  starts demo_recorder.py, starts the stack, then for each floor: says a search command (a random phrasing), waits until the
  search is done, says a go-home command (another phrasing), waits for the landing. Then it stops the stack and the recorder.
Each command becomes one episode in demos/ (demo_recorder.py). One line per episode goes to demos/runs.jsonl.
The simulator window stays visible; stop with Ctrl+C (the stack is stopped and the recorder saves what it has)."""
import argparse, asyncio, json, os, random, signal, subprocess, sys, time
import aiohttp

HERE = os.path.dirname(os.path.abspath(__file__)); WORLDS = f"{HERE}/../building/worlds"
ORD = ["ground", "first", "second", "third", "fourth"]; NUM = ["zero", "one", "two", "three", "four"]; NTH = ["0th", "1st", "2nd", "3rd", "4th"]
SEARCH = ["search floor {n}", "search the {o} floor", "look for people on floor {w}", "check floor {n} for people",
          "find everyone on the {t} floor", "sweep floor {n}", "search level {n}", "scan the {o} floor for people"]
HOME = ["go home", "come back and land", "return home", "fly back to the start and land"]
SEARCH_LIMIT_S, HOME_LIMIT_S = 3 * 3600, 1800          # real seconds


def phrase(k, rng):
    t = rng.choice(SEARCH if k > 0 else SEARCH + ["search the ground floor", "look for people on the ground floor"])
    if k == 0 and "{t}" in t: t = "search floor {n}"     # "0th floor" is not something people say
    return t.format(n=k, o=ORD[k], w=NUM[k], t=NTH[k])


async def building(b, floors, rng, log):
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
            for k in floors:
                for text, done, limit in ((phrase(k, rng), ("Finished searching", "The search stopped at step"), SEARCH_LIMIT_S), (rng.choice(HOME), ("Landed.",), HOME_LIMIT_S)):
                    n0 = len(st["events"]); t1 = time.time(); await send(dict(type="command", text=text)); log(f"{b}: said '{text}'")
                    over = lambda: [e for e in st["events"][n0:] if any(e["text"].startswith(x) or x in e["text"] for x in done) or e["kind"] == "error"]
                    ok = await wait(lambda: bool(over()), limit); e = over()
                    end = e[0]["text"] if e else "timed out"
                    log(f"{b}: '{text}' -> {end} ({(time.time() - t1) / 60:.0f} min)")
                    with open(f"{HERE}/demos/runs.jsonl", "a") as f: f.write(json.dumps(dict(building=b, floor=k, text=text, end=end, minutes=round((time.time() - t1) / 60, 1), at=time.strftime("%m-%d %H:%M"))) + "\n")
                    if not ok or e[0]["kind"] == "error":                       # something went wrong: get it on the ground and leave this building
                        await send(dict(type="command", text="land")); await wait(lambda: st["status"] and st["status"]["mode"] == "on ground", 300); return
                    if "The search stopped at step" in end: break                  # battery landing: it is home already
                    await asyncio.sleep(5)
            task.cancel()
    finally:
        async with aiohttp.ClientSession() as s, s.ws_connect("http://localhost:8080/ws", max_msg_size=0) as ws:
            await ws.send_str(json.dumps(dict(type="stop"))); await asyncio.sleep(20)
        rec.send_signal(signal.SIGINT); rec.wait(30); log(f"{b}: stack stopped, recorder closed")


async def main(a):
    rng = random.Random(a.seed); os.makedirs(f"{HERE}/demos", exist_ok=True); out = open(f"{HERE}/demos/run_demos.log", "a")
    def log(*x): line = time.strftime("%H:%M:%S ") + " ".join(map(str, x)); print(line, flush=True); out.write(line + "\n"); out.flush()
    for b in a.buildings: await building(b, a.floors, rng, log)
    log("all done")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("buildings", nargs="+"); ap.add_argument("--floors", type=int, nargs="+", default=[0, 1]); ap.add_argument("--seed", type=int, default=0)
    asyncio.run(main(ap.parse_args()))
