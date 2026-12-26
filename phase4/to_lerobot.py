"""Turn the recorded demonstrations (demos/*/, from demo_recorder.py) into one LeRobot dataset, for SmolVLA and pi0.5.
   ~/lerobot_env/bin/python to_lerobot.py [--out lerobot/indoor_search] [--skip-interrupted]

Runs in the LeRobot environment (Python 3.12, ~/lerobot_env), not in the ROS one.
One demo folder = one episode, put on an even grid of 10 frames a second (for each 0.1 s the nearest recorded frame: the recorder
misses some, and saved only 8 a second before issue 47; the true time of every frame is in data.npz):
  observation.images.front   the front camera, 320x180        (training renames it camera1, the name smolvla_base expects)
  observation.images.map     the map around the drone, 128x128 (camera2)
  observation.state          x, y, z, sin/cos heading, floor, battery
  action                     forward, left, up (m/s), turn (rad/s): what the expert asked for, in the drone's frame
  task                       the operator's words ("search the first floor")
Episodes that failed are left out; "interrupted" ones (a new command came) are kept unless --skip-interrupted:
the drone was doing the right thing for those words until the new command. Episodes under --min-seconds are left out.
Sentences: a flight for "search floor 1" is right for every other way of saying it too. So every 5 seconds of a flight get another sentence
from phrases.txt (one time in four the typed one). --typed-only: keep only what was typed.
Map marks (map_marks.py): seen floor and the whole path are drawn on the recorded map pictures. A "go home" goes on with the marks of the
search before it, as in flight. --no-marks: the pictures as recorded (the pilot model of 2026-12-23 was trained that way)."""
import argparse, glob, json, os, random, re, shutil
import av, numpy as np
from lerobot.datasets import LeRobotDataset
import phrases as PH
from map_marks import Marks

HERE = os.path.dirname(os.path.abspath(__file__))


def frames(path):
    """All frames of a video, as RGB arrays (height, width, 3)."""
    with av.open(path) as c:
        for f in c.decode(video=0): yield f.to_ndarray(format="rgb24")


def repeats(t, fps):
    """How often each recorded frame is used, so that the episode has one frame every 1/fps s: the nearest one in time."""
    grid = np.arange(t[0], t[-1] + 0.5 / fps, 1.0 / fps); j = np.clip(np.searchsorted(t, grid), 1, len(t) - 1)
    near = np.where(grid - t[j - 1] <= t[j] - grid, j - 1, j); return np.bincount(near, minlength=len(t))


def floor_of(m):
    """The floor a search was for, from the commander's own words ("Searching floor 1: ..."), or None."""
    hit = [re.match(r"Searching floor (\d)", e["text"]) for e in m["events"] if e["kind"] == "search"]; return int(hit[0][1]) if hit and hit[0] else None


def main(a):
    size = lambda f: os.path.getsize(f) if os.path.exists(f) else 0
    eps = sorted(glob.glob(f"{a.demos}/*/")); cut = [d for d in eps if not (size(f"{d}/meta.json") and size(f"{d}/data.npz"))]; eps = [d for d in eps if d not in cut]
    for d in cut: print(f"left out, cut off by a crash: {os.path.basename(d[:-1])}")
    metas = [json.load(open(f"{d}/meta.json")) for d in eps]
    keep = [(d, m) for d, m in zip(eps, metas) if not m["outcome"].startswith("failed") and not (a.skip_interrupted and m["outcome"].startswith("interrupted"))]
    span = lambda d: float(np.ptp(np.load(f"{d}/data.npz")["t"]))
    keep = [(d, m) for d, m in keep if span(d) >= a.min_seconds]
    print(f"{len(eps)} demos, {len(keep)} kept")
    if not keep: return
    m0 = keep[0][1]; W, H = m0["front"]; R = m0["map_px"]
    features = {
        "observation.images.front": dict(dtype="video", shape=(H, W, 3), names=["height", "width", "channel"]),
        "observation.images.map": dict(dtype="video", shape=(R, R, 3), names=["height", "width", "channel"]),
        "observation.state": dict(dtype="float32", shape=(len(m0["state"]),), names=m0["state"]),
        "action": dict(dtype="float32", shape=(len(m0["action"]),), names=m0["action"]),
    }
    if os.path.exists(a.out): shutil.rmtree(a.out)                        # made again from demos/ every time
    ds = LeRobotDataset.create(repo_id="local/indoor_search", fps=m0["fps"], features=features, root=a.out, robot_type="indoor_drone")
    total = 0; marks, where = None, None; words = {} if a.typed_only else PH.load(); used = set()
    for d, m in keep:
        rng = random.Random(os.path.basename(d[:-1])); k = floor_of(m); vary = m["command"] in words and (m["command"] != "search" or k is not None); task = m["task"]
        z = np.load(f"{d}/data.npz"); state, action, t = z["state"].astype(np.float32), z["action"].astype(np.float32), z["t"]
        times = repeats(t, m["fps"]); n = seen = 0
        if m["command"] == "search" or m["building"] != where: marks, where = Marks(), m["building"]         # one search per flight: a search starts a new flight
        for i, (front, mp) in enumerate(zip(frames(f"{d}/front.mp4"), frames(f"{d}/map.mp4"))):
            if i >= len(state): break
            seen += 1; mp = mp if a.no_marks else marks.add(mp, state[i])
            for _ in range(times[i]):
                if n % (5 * m["fps"]) == 0: task = PH.pick(words, m["command"], k, rng) if vary and rng.random() < .75 else m["task"]; used.add(task)
                ds.add_frame({"observation.images.front": front, "observation.images.map": mp,
                              "observation.state": state[i], "action": action[i], "task": task}); n += 1
        if seen != len(state): print(f"  {os.path.basename(d[:-1])}: {len(state)} rows but {seen} video frames: used {seen}")
        ds.save_episode(); total += n
        print(f"  {os.path.basename(d[:-1])}: '{m['task']}' ({m['outcome']}), {n} frames")
    ds.finalize()
    print(f"{len(used)} different sentences"); print(f"dataset: {len(keep)} episodes, {total} frames ({total / m0['fps'] / 60:.1f} min) -> {a.out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=f"{HERE}/lerobot/indoor_search"); ap.add_argument("--skip-interrupted", action="store_true")
    ap.add_argument("--demos", default=f"{HERE}/demos"); ap.add_argument("--typed-only", action="store_true", help="no extra sentences from phrases.txt")
    ap.add_argument("--no-marks", action="store_true", help="map pictures as recorded, without seen floor and whole path")
    ap.add_argument("--min-seconds", type=float, default=10.0, help="shorter episodes teach nothing (a command cut off at once)")
    main(ap.parse_args())
