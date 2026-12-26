"""Does the trained VLA do what the expert did? Shows it recorded moments and compares its answer with what the expert flew next. No simulator.
   python3 check_vla.py demos/val_00_1224_120000 [more ...] [--every 5]          (vla_server.py must be running)
   --no-marks: for a model trained without map_marks.py (the pilot of 2026-12-23)
Use recordings the model was NOT trained on; on its own training flights it can only show that it learned them by heart.

For the next 1 and 5 seconds, the mean error of forward, left, up (m/s) and turn (rad/s), next to two simple pilots that need no model:
  stand still   always 0
  keep going    whatever the expert is doing right now, unchanged
A useful VLA beats both, most of all "keep going" over 5 seconds."""
import argparse, json
import cv2, numpy as np
import vla_server as VS
from map_marks import Marks


def video(path):
    v = cv2.VideoCapture(path); out = []
    while (r := v.read())[0]: out.append(r[1][:, :, ::-1])                       # RGB
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("episodes", nargs="+"); ap.add_argument("--every", type=float, default=5.0, help="seconds between the moments shown"); ap.add_argument("--no-marks", action="store_true"); a = ap.parse_args()
    conn = VS.connect(); rows = {n: {h: [] for h in (10, 50)} for n in ("VLA", "stand still", "keep going")}; took = []
    for ep in a.episodes:
        m, z = json.load(open(f"{ep}/meta.json")), np.load(f"{ep}/data.npz"); t, state, act = z["t"], z["state"], z["action"]; front, map_ = video(f"{ep}/front.mp4"), video(f"{ep}/map.mp4")
        if not a.no_marks: marks = Marks(); map_ = [marks.add(p.copy(), s) for p, s in zip(map_, state)]
        for t0 in np.arange(t[0], t[-1] - 5.0, a.every):
            i = int(np.searchsorted(t, t0)); j = np.searchsorted(t, t[i] + np.arange(50) / 10).clip(0, len(t) - 1); true = act[j]
            got, s = VS.ask(conn, front[i], map_[i], state[i], m["task"]); took.append(s)
            for n, guess in (("VLA", got[:50]), ("stand still", np.zeros_like(true)), ("keep going", np.repeat(act[i:i + 1], 50, 0))):
                for h in (10, 50): rows[n][h].append(np.abs(guess[:h] - true[:h]).mean(0))
        print(f"{ep.rstrip('/').split('/')[-1]}: '{m['task']}', {len(took)} moments so far", flush=True)
    print(f"\n{'mean error':12s} {'next':>5s} {'forward':>8s} {'left':>8s} {'up':>8s} {'turn':>8s}")
    for h in (10, 50):
        for n in rows: print(f"{n:12s} {h // 10:3d} s " + " ".join(f"{v:8.3f}" for v in np.mean(rows[n][h], 0)))
    print(f"\n{len(took)} moments, model {np.median(took):.2f} s each")
