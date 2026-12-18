"""Phase 1 exit check (also works on any other building: give its JSON file as argument): fly the test building with every sensor on, and compare what the sensors saw with the building's real surfaces.
   ./start.sh x500 --sensors --building ../building/worlds/phase1_test.json   then   python3 check_exit.py"""
import json, os, subprocess, sys, threading, time
import numpy as np, rclpy
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2, Range
from scipy.spatial.transform import Rotation, Slerp
HERE = os.path.dirname(os.path.abspath(__file__)); B = HERE + "/../building"; sys.path.insert(0, B); import layout as L
P = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("i", "<f4"), ("t", "<f4"), ("ring", "<u2"), ("pad", "<u2")]); world = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else f"{B}/worlds/phase1_test.json"
d = json.load(open(world)); lo, hi = np.array([b["lo"] for b in d["boxes"]]), np.array([b["hi"] for b in d["boxes"]]); person = np.array([b["kind"] == "person" for b in d["boxes"]]); glass = np.array([b["kind"] == "glass" for b in d["boxes"]]); st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
rclpy.init(); n = rclpy.create_node("check_exit"); rng = np.random.default_rng(0); count, times, keep, odom, K = {}, {}, dict(lidar=[], depth=[], range=[]), [], []
TOPICS = {"/lidar/points": (PointCloud2, 10), "/imu/data": (Imu, 250), "/camera/color/image_raw": (Image, 12.5), "/camera/aligned_depth_to_color/image_raw": (Image, 12.5), "/camera/color/camera_info": (CameraInfo, 12.5), "/rangefinder/range": (Range, 50), "/ground_truth/odom": (Odometry, 50)}
def got(name):
    def cb(m):
        count[name] = count.get(name, 0) + 1; t = st(m); times.setdefault(name, [t, t])[1] = t
        if name == "/ground_truth/odom": p, q = m.pose.pose.position, m.pose.pose.orientation; odom.append([t, p.x, p.y, p.z, q.x, q.y, q.z, q.w])
        elif name == "/camera/color/camera_info" and not K: K.append(np.array(m.k).reshape(3, 3))
        elif name == "/rangefinder/range": keep["range"].append((t, m.range))
        elif name == "/lidar/points" and count[name] % 8 == 0: a = np.frombuffer(m.data, P); a = a[rng.integers(0, len(a), 800)]; keep["lidar"].append((t + a["t"], np.stack([a["x"], a["y"], a["z"]], 1)))
        elif name.startswith("/camera/aligned") and count[name] % 10 == 0:
            z = np.frombuffer(m.data, "<u2").reshape(m.height, m.width); v, u = rng.integers(8, m.height - 8, 500), rng.integers(8, m.width - 8, 500); keep["depth"].append((t, u, v, z[v, u] / 1000.0))
    return cb
for k, (ty, _) in TOPICS.items(): n.create_subscription(ty, k, got(k), 200)
done = threading.Event(); sp = threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=.05) for _ in iter(done.is_set, True)]); sp.start()
run = subprocess.run([sys.executable, "-W", "ignore", B + "/fly_building.py", world, "--look", "--out", HERE + "/logs/exit_flight.json"]); time.sleep(1); done.set(); sp.join(); fl = json.load(open(HERE + "/logs/exit_flight.json")); ok = fl["ok"]
print(f"\nflight: {fl['doors']}/{fl['doors_total']} doors, stairs {fl['stairs']}, landed {fl.get('landed')}, smallest gap {fl.get('smallest_gap_m')} m")
for k, (_, want) in TOPICS.items(): r = (count.get(k, 0) - 1) / max(times[k][1] - times[k][0], 1e-6) if k in times else 0; good = abs(r - want) < .06 * want; ok &= good; print(f"{'OK ' if good else 'BAD'} {k:45s} {r:6.1f} per second (should be {want}), {count.get(k, 0)} messages")
O = np.array(odom); sl = Slerp(O[:, 0], Rotation.from_quat(O[:, 4:])); at = lambda t: (np.stack([np.interp(t, O[:, 0], O[:, i]) for i in (1, 2, 3)], -1), sl(np.clip(t, O[0, 0], O[-1, 0])))
def surface(Q, skip):
    """Distance from each point to the nearest real surface (walls, furniture, people's bodies are left out as `skip`)."""
    out = np.empty(len(Q))
    for i in range(0, len(Q), 400):
        q = Q[i:i + 400, None]; o = np.maximum(0, np.maximum(lo - q, q - hi)); e = np.linalg.norm(o, axis=2); inside = (e == 0); e = np.where(inside, np.minimum(q - lo, hi - q).min(2), e); e[:, skip] = 9; out[i:i + 400] = np.minimum(e.min(1), np.abs(q[:, 0, 2]))
    return out
near_person = lambda Q: ((Q[:, None] > lo[person] - .3) & (Q[:, None] < hi[person] + .3)).all(2).any(1)
t = np.concatenate([a for a, _ in keep["lidar"]]); X = np.concatenate([b for _, b in keep["lidar"]]); p, R = at(t); Q = R.apply(X + [0, 0, .13]) + p; r = np.linalg.norm(X, axis=1); body = near_person(Q); m = ~body & (r < 25); e = surface(Q[m], person); good = np.median(e) < .03 and np.percentile(e, 95) < .08; ok &= good
print(f"{'OK ' if good else 'BAD'} LiDAR against the building: half of {m.sum()} points within {np.median(e) * 100:.1f} cm of a real surface, 95% within {np.percentile(e, 95) * 100:.1f} cm; {body.sum()} points landed on people")
f = K[0]; T, u, v, z = (np.concatenate([np.full(500, a[0]) if i == 0 else a[i] for a in keep["depth"]]) for i in range(4)); m = (z > .3) & (z < 5); X = np.stack([z, -(u - f[0, 2]) / f[0, 0] * z, -(v - f[1, 2]) / f[1, 1] * z], 1)[m]; p, R = at(T[m]); Q = R.apply(X + [.12, 0, -.06]) + p; m = ~near_person(Q); e = surface(Q[m], person); good = np.median(e) < .04 and np.percentile(e, 95) < .15; ok &= good
print(f"{'OK ' if good else 'BAD'} depth camera (up to 5 m): half of {m.sum()} points within {np.median(e) * 100:.1f} cm, 95% within {np.percentile(e, 95) * 100:.1f} cm")
T, z = np.array(keep["range"]).T; p, R = at(T); o = R.apply([0, 0, -.05]) + p; dn = R.apply([0, 0, -1.0]); want = []
for a, b in zip(o[::25], dn[::25]):
    with np.errstate(divide="ignore", invalid="ignore"): t0, t1 = (lo - a) / b, (hi - a) / b
    a0, a1 = np.minimum(t0, t1).max(1), np.maximum(t0, t1).min(1); h = a0[(a0 < a1) & (a0 > 0) & ~person]; want.append(min(h.min() if len(h) else 99, a[2] / -b[2]))
e = np.abs(z[::25] - want); good = np.median(e) < .02 and np.percentile(e, 90) < .06; ok &= good; print(f"{'OK ' if good else 'BAD'} rangefinder: half of readings within {np.median(e) * 100:.1f} cm of the real height, 90% within {np.percentile(e, 90) * 100:.1f} cm")
print("SENSORS AND FLIGHT IN " + d["name"] + ":" if len(sys.argv) > 1 else "PHASE 1 EXIT CHECK:", "PASS" if ok else "FAIL")
