"""Score a localization run against the simulator's true position, floor by floor.
   Usage: python3 eval_lio.py val_04 runs/val_04_lio.csv [plot.png]
   The estimate starts in its own frame (the drone's pose at start), so it is placed in the world using only the first pose: what the drone itself
   would know. "error" = distance between estimated and true position at the same moment. The plan's gate: absolute trajectory error (root-mean-square) under 0.3 m on every floor. The worst single moment is shown too."""
import json, os, sys
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
from rosbag2_py import SequentialReader, StorageOptions, ConverterOptions
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
D = os.path.dirname(os.path.abspath(__file__)); name, est_csv = sys.argv[1], sys.argv[2]
plan = json.load(open(f"{D}/../building/worlds/{name}.json")); levels = np.array(plan["levels"])

def truth():
    r = SequentialReader(); r.open(StorageOptions(uri=f"{D}/bags/{name}", storage_id="sqlite3"), ConverterOptions("", "")); r.set_filter(__import__("rosbag2_py").StorageFilter(topics=["/ground_truth/odom"]))
    rows = []
    while r.has_next():
        _, data, _ = r.read_next(); m = deserialize_message(data, Odometry); p, q = m.pose.pose.position, m.pose.pose.orientation
        rows.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    return np.array(rows)

T = truth(); E = np.loadtxt(est_csv, delimiter=",", skiprows=1, ndmin=2)
E = E[(E[:, 0] >= T[0, 0]) & (E[:, 0] <= T[-1, 0])]
tp = np.column_stack([np.interp(E[:, 0], T[:, 0], T[:, i]) for i in (1, 2, 3)]); tq = Slerp(T[:, 0], R.from_quat(T[:, 4:8]))(E[:, 0])
eq = R.from_quat(E[:, 4:8])
start = tq[0] * eq[0].inv()                                     # world <- estimate frame, from the first pose only
ep = start.apply(E[:, 1:4] - E[0, 1:4]) + tp[0]
err = np.linalg.norm(ep - tp, axis=1); herr = np.linalg.norm((ep - tp)[:, :2], axis=1); verr = np.abs(ep[:, 2] - tp[:, 2])
yaw_err = np.degrees(np.abs(((start * eq).inv() * tq).magnitude()))
floor = np.clip(np.searchsorted(levels, tp[:, 2] + 0.5, side="right") - 1, 0, len(levels) - 1)
# Best-fit alignment (the usual "ATE" in papers), for comparison only: it hides the error that the start pose causes.
mu_e, mu_t = ep.mean(0), tp.mean(0); U, S, Vt = np.linalg.svd((tp - mu_t).T @ (ep - mu_e)); Rf = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
ate = np.sqrt(np.mean(np.sum(((ep - mu_e) @ Rf.T + mu_t - tp) ** 2, axis=1)))
dist = np.sum(np.linalg.norm(np.diff(tp, axis=0), axis=1))
print(f"{name}: {len(E)} poses over {E[-1,0]-E[0,0]:.0f} s and {dist:.0f} m flown (true {T[-1,0]-T[0,0]:.0f} s)")
print(f"{'floor':>5} {'time s':>7} {'ATE m':>6} {'mean m':>7} {'worst m':>8} {'side m':>7} {'height m':>9}  ATE under 0.3 m? (plan's gate)")
res = {}
for k in range(len(levels)):
    s = floor == k
    if not s.any(): continue
    ate_k = float(np.sqrt(np.mean(err[s] ** 2)))      # root-mean-square error on this floor: the plan's "absolute trajectory error per floor"
    res[k] = dict(seconds=float(s.sum() * np.median(np.diff(E[:, 0]))), ate=ate_k, mean=float(err[s].mean()), worst=float(err[s].max()))
    print(f"{k:>5} {res[k]['seconds']:>7.0f} {ate_k:>6.3f} {err[s].mean():>7.3f} {err[s].max():>8.3f} {herr[s].max():>7.3f} {verr[s].max():>9.3f}  {'yes' if ate_k < 0.3 else 'NO'}")
print("PASS: every floor under 0.3 m" if all(v['ate'] < 0.3 for v in res.values()) else "FAIL: a floor is over 0.3 m", "| worst single moment", f"{err.max():.2f} m")
print(f"whole flight: mean {err.mean():.3f} m, worst {err.max():.3f} m at t={E[err.argmax(),0]:.0f} s, end {err[-1]:.3f} m, worst heading error {yaw_err.max():.2f} deg")
print(f"best-fit ATE (papers' number, for comparison): {ate:.3f} m;  drift per 100 m flown: {100 * err[-1] / dist:.2f} m")
gaps = np.diff(E[:, 0]); print(f"largest gap between poses: {gaps.max():.2f} s" + ("  (FAST-LIO2 fell behind or lost scans)" if gaps.max() > 0.5 else ""))
json.dump(dict(name=name, floors=res, mean=float(err.mean()), worst=float(err.max()), end=float(err[-1]), ate=float(ate), metres=float(dist), passed=bool(all(v['ate'] < 0.3 for v in res.values())), worst_moment_under_0_3=bool(err.max() < 0.3), side=float(herr.max()), height=float(verr.max()), gap=float(gaps.max())), open(est_csv[:-4] + "_score.json", "w"), indent=1)
if len(sys.argv) > 3:
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    f, a = plt.subplots(2, 1, figsize=(11, 7)); t = E[:, 0] - E[0, 0]
    a[0].plot(tp[:, 0], tp[:, 1], "k", lw=.8, label="true"); a[0].plot(ep[:, 0], ep[:, 1], "r", lw=.6, label="FAST-LIO2"); a[0].axis("equal"); a[0].legend(); a[0].set_title(f"{name}: path seen from above")
    a[1].plot(t, err, "r", lw=.8, label="position error"); a[1].axhline(.3, ls="--", c="g", label="0.3 m target"); a[1].plot(t, floor * .1, "k", lw=.6, label="floor x 0.1")
    a[1].set_xlabel("seconds"); a[1].set_ylabel("m"); a[1].legend(); f.tight_layout(); f.savefig(sys.argv[3], dpi=110)
