"""Safety filter: sits between whoever flies the drone (later the VLA) and PX4. It changes a velocity command only as much as needed,
so that the drone never comes closer to anything than the minimum gap.   safe_velocity(v, obstacles) -> (safe v, what it did)

The rule, for every obstacle point i near the drone (n_i = direction from the drone to it, d_i = distance):
        speed towards i  <=  ALPHA * (d_i - RADIUS - GAP)
  Far away the limit is big and nothing changes. Close by, the drone may only approach slowly, and at the minimum gap not at all.
  If it is already too close, the limit is negative: it must move away. Speed along a wall (sideways to n_i) is never limited,
  so the drone can slide along a wall or go straight through a door.
  ALPHA = 0.6 per second: the drone needs ~0.3 s to reach a new speed, and with that delay the braking overshoots (like braking late)
  when ALPHA > 1 / (4 x delay) = 0.83. At 0.6 it does not overshoot for delays up to 0.4 s. Price: it approaches walls slowly
  (0.3 m/s at 0.5 m from the minimum gap).
  (This is a "control barrier function". The safe command is the one nearest to the asked one that keeps every rule: found by
  projecting onto each rule in turn, a few rounds.)

Obstacles come from the live LiDAR scan, not from the 10 cm map: in a 0.90 m door there are only 7.7 cm beside the propellers,
finer than a map cell. Only points in the height band the drone's body sweeps count (floor and ceiling are not walls).
The VLA never sees this filter; every change it makes is logged and becomes a metric (plan: "interventions").

Offline check, no simulator (a minute):  python3 safety_filter.py val_04
  A simulated drone in the real building geometry, flown by a deliberately bad pilot:
    walls: flies at 1 m/s straight into the wall from many spots         -> must stop before touching
    doors: aims 20 cm beside the middle of every door, with noise           -> must get through without touching
  Each test with the filter off and on."""
import argparse, json, math, os
import numpy as np

RADIUS, GAP, ALPHA, LOOK, BAND = 0.373, 0.03, 0.6, 1.5, (-0.30, 0.40)   # body to prop tip; minimum gap; 1/s (see below); points nearer than LOOK m count; height band around the body
HERE = os.path.dirname(os.path.abspath(__file__))


def body_points(scan_xyz, max_points=400):
    """LiDAR points (body frame, LiDAR 13 cm above the body centre) that could touch the drone: in its height band and within LOOK m.
    Thinned to one point per 5 cm, nearest first, so the filter stays fast."""
    p = scan_xyz + [0, 0, 0.13]; r = np.hypot(p[:, 0], p[:, 1]); p = p[(p[:, 2] > BAND[0]) & (p[:, 2] < BAND[1]) & (r < LOOK) & (r > 0.05)]
    p = p[np.unique(np.floor(p[:, :2] / 0.05).astype(np.int64) @ [1, 1 << 20], return_index=True)[1]]
    return p[np.argsort(np.hypot(p[:, 0], p[:, 1]))[:max_points], :2]


def safe_velocity(v, obs, rounds=20):
    """v: asked horizontal velocity (2,), in the same frame as obs; obs: obstacle points relative to the drone centre (N x 2).
    Returns (safe velocity, dict(changed = how much the command was changed in m/s, nearest = gap to the nearest point in m))."""
    v = np.asarray(v, float); out = v.copy()
    if len(obs) == 0: return out, dict(changed=0.0, nearest=float("inf"))
    d = np.hypot(obs[:, 0], obs[:, 1]); n = obs / d[:, None]; limit = ALPHA * (d - RADIUS - GAP)
    for _ in range(rounds):                                     # project onto every broken rule, a few rounds (they can push each other)
        broken = n @ out - limit
        if broken.max() <= 1e-4: break
        k = np.argmax(broken); out = out - broken[k] * n[k]
    return out, dict(changed=float(np.linalg.norm(out - v)), nearest=float(d.min() - RADIUS))


if __name__ == "__main__":
    import sys; sys.path.insert(0, f"{HERE}/../building"); import layout as BL
    ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--seed", type=int, default=1); a = ap.parse_args()
    plan = json.load(open(f"{HERE}/../building/worlds/{a.name}.json")); sp = BL.Space(plan); rng = np.random.default_rng(a.seed)
    solid = {k: sp.grid(k, (BL.FLY + BAND[0], BL.FLY + BAND[1])) <= 0 for k in range(len(plan["levels"]))}       # 5 cm cells, true geometry
    pts = {k: np.column_stack([sp.x0 + (np.nonzero(s)[0] + .5) * sp.RES, sp.y0 + (np.nonzero(s)[1] + .5) * sp.RES]) for k, s in solid.items()}
    from scipy.spatial import cKDTree; tree = {k: cKDTree(v) for k, v in pts.items()}
    def near(k, p): return pts[k][tree[k].query_ball_point(p, LOOK)] - p                 # the "scan": real obstacle points near the drone
    def gap(k, p): return float(tree[k].query(p)[0]) - RADIUS - sp.RES / 2              # true gap from the propeller tips
    DT, RESP, VMAX = 0.05, 0.3, 1.0                                                      # 20 Hz; the drone reaches the asked speed in ~0.3 s
    def fly(k, p, want, use, T):
        """want(p) -> asked velocity. Returns (smallest true gap, final position, total change made by the filter in m/s·s)."""
        p, v, low, fix = np.array(p, float), np.zeros(2), 9.0, 0.0
        for _ in range(int(T / DT)):
            cmd = want(p); cmd = cmd * min(1, VMAX / max(np.linalg.norm(cmd), 1e-9))
            if use: cmd, info = safe_velocity(cmd, near(k, p)); fix += info["changed"] * DT
            v += (cmd - v) * DT / RESP; p = p + v * DT; low = min(low, gap(k, p))
            if low < 0: break
        return low, p, fix
    # walls: from free spots 1.5 m from a wall, fly straight at the nearest wall
    res = {}
    for use in (False, True):
        r = np.random.default_rng(a.seed); W = []
        for _ in range(40):
            k = int(r.integers(len(plan["levels"]))); c = sp.clear[k]; i, j = np.nonzero((c > 1.2) & (c < 1.6)); m = r.integers(len(i)); p = np.array(sp.xy(i[m], j[m]))
            q = pts[k][tree[k].query(p)[1]]; u = (q - p) / np.linalg.norm(q - p)
            W.append(fly(k, p, lambda p, u=u: u * VMAX, use, 6.0)[0])
        D = []
        for q in plan["doors"]:
            k, ax = q["floor"], q["axis"]; t = np.eye(2)[1 - ax]; nrm = np.eye(2)[ax]; mid = np.zeros(2); mid[ax], mid[1 - ax] = q["at"], q["centre"]
            for s in (-1, 1):
                p0, goal = mid - s * 0.9 * nrm, mid + s * 0.9 * nrm; aim = goal + 0.20 * t * (1 if r.random() < .5 else -1)
                if gap(k, p0) < 0.05 or gap(k, goal) < 0.05: continue                      # start or goal not free (door at a corner)
                want = lambda p, aim=aim: (aim - p) / max(np.linalg.norm(aim - p), .3) * 0.6 + r.normal(0, 0.05, 2)
                low, end, fix = fly(k, p0, want, use, 8.0); D.append((low, np.linalg.norm(end - goal) < 0.4 or (end - mid) @ nrm * s > 0.5, q["width"]))
        res[use] = (np.array(W), D)
    print(f"{a.name}: simulated drone in the real building, bad pilot. Gap = propeller tip to the nearest surface (true geometry).")
    for use in (False, True):
        W, D = res[use]; dl = np.array([x[0] for x in D]); thr = np.array([x[1] for x in D])
        print(f"filter {'ON ' if use else 'OFF'}: walls: {np.sum(W < 0)} of {len(W)} crashed, smallest gap {W.min() * 100:+.1f} cm | "
              f"doors aimed 20 cm off: {np.sum(dl < 0)} of {len(D)} touched, {thr.sum()} got through, smallest gap {dl.min() * 100:+.1f} cm")
    W, D = res[True]; ok = (W >= 0).all() and all(x[0] >= 0 for x in D) and all(x[1] for x in D)
    print("PASS" if ok else "FAIL", "(pass = with the filter on, nothing touched and every door passed)")
