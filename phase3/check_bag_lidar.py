"""Is the recorded LiDAR right on every floor? Places each point with the TRUE pose and measures its distance to the building's real boxes.
   Also the height bias on floors and ceilings: if LiDAR sees them too low or too high, the error is in the sensor, not in FAST-LIO2.
   Usage: python3 check_bag_lidar.py val_04 [every_nth_scan]"""
import json, os, sys
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
D = os.path.dirname(os.path.abspath(__file__)); name = sys.argv[1]; every = int(sys.argv[2]) if len(sys.argv) > 2 else 40
plan = json.load(open(f"{D}/../building/worlds/{name}.json")); levels = np.array(plan["levels"])
lo, hi = np.array([b["lo"] for b in plan["boxes"]]), np.array([b["hi"] for b in plan["boxes"]]); kind = np.array([b["kind"] for b in plan["boxes"]])
skip = (kind == "person") | (kind == "glass")
POINT = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("intensity", "<f4"), ("time", "<f4"), ("ring", "<u2"), ("pad", "<u2")])
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=f"{D}/bags/{name}", storage_id="sqlite3"), rosbag2_py.ConverterOptions("", ""))
r.set_filter(rosbag2_py.StorageFilter(topics=["/ground_truth/odom", "/lidar/points"]))
odo, scans, n = [], [], 0
st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
while r.has_next():
    topic, data, _ = r.read_next()
    if topic == "/ground_truth/odom":
        m = deserialize_message(data, Odometry); p, q = m.pose.pose.position, m.pose.pose.orientation; odo.append((st(m), p.x, p.y, p.z, q.x, q.y, q.z, q.w))
    else:
        n += 1
        if n % every: continue
        m = deserialize_message(data, PointCloud2); a = np.frombuffer(bytes(m.data), POINT)[::4]; scans.append((st(m), a))
O = np.array(odo); sl = Slerp(O[:, 0], R.from_quat(O[:, 4:]))
def dist(Q):
    out, which = np.empty(len(Q)), np.empty(len(Q), int)
    for i in range(0, len(Q), 300):
        q = Q[i:i + 300, None]; o = np.maximum(0, np.maximum(lo - q, q - hi)); e = np.linalg.norm(o, axis=2)
        e = np.where(e == 0, np.minimum(q - lo, hi - q).min(2), e); e[:, skip] = 9; out[i:i + 300] = e.min(1); which[i:i + 300] = e.argmin(1)
    return out, which
print(f"{name}: {len(scans)} scans checked (every {every}th), points placed with the true pose at their own time")
print(f"{'floor':>5} {'points':>7} {'median cm':>10} {'95% cm':>7} {'floor/ceiling height bias cm':>29}")
rows = {}
for t0, a in scans:
    t = np.clip(t0 + a["time"].astype(float), O[0, 0], O[-1, 0]); p = np.column_stack([np.interp(t, O[:, 0], O[:, i]) for i in (1, 2, 3)])
    X = np.column_stack([a["x"], a["y"], a["z"]]).astype(float); Q = sl(t).apply(X + [0, 0, .13]) + p
    k = int(np.clip(np.searchsorted(levels, p[0, 2] + .5, side="right") - 1, 0, len(levels) - 1))
    e, w = dist(Q)
    # horizontal surfaces: point is near the top or bottom face of its nearest box -> signed height error
    top, bot = np.abs(Q[:, 2] - hi[w, 2]), np.abs(Q[:, 2] - lo[w, 2])
    inxy = ((Q[:, :2] > lo[w, :2] + .05) & (Q[:, :2] < hi[w, :2] - .05)).all(1)
    dz = np.where(top < bot, Q[:, 2] - hi[w, 2], Q[:, 2] - lo[w, 2]); h = inxy & (np.minimum(top, bot) < .3) & (e < .3)
    rows.setdefault(k, ([], [])); rows[k][0].append(e[e < 2]); rows[k][1].append(dz[h])
for k in sorted(rows):
    e = np.concatenate(rows[k][0]); dz = np.concatenate(rows[k][1])
    print(f"{k:>5} {len(e):>7} {np.median(e) * 100:>10.1f} {np.percentile(e, 95) * 100:>7.1f} {np.median(dz) * 100:>+29.1f}")
