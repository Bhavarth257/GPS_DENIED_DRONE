"""Test floor_manager_node.py on a recorded flight in about a minute, without the simulator.   python3 replay_node.py val_00 [--slip 0.5] [--tag imu]

Feeds the recording straight into the live node: FAST-LIO2's saved path (runs/NAME_lio.csv), the rangefinder and the LiDAR scans. Then scores the result floor by floor.
--tag: use another FAST-LIO2 run, runs/NAME_TAG_lio.csv (made by run_lio.sh with a tag).
--slip: adds a sideways slip (metres) in the second half, like the one in the first live flight.
The scans of a flight are taken out of the recording once and kept in bags/scans/."""
import argparse, json, os, time
import numpy as np, rclpy
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from scipy.spatial.transform import Rotation as R, Slerp
from sensor_msgs.msg import PointCloud2, PointField, Range
import floor_manager_node as N
HERE = os.path.dirname(os.path.abspath(__file__)); secs = N.secs


def read(name, topic, kind):
    r = SequentialReader(); r.open(StorageOptions(uri=f"{HERE}/bags/{name}", storage_id="sqlite3"), ConverterOptions("", "")); r.set_filter(StorageFilter(topics=[topic]))
    while r.has_next(): yield deserialize_message(r.read_next()[1], kind)


def scans(name, E):
    """A LiDAR scan every 0.5 s as seen from the drone's body, 10 cm grid. Every point is moved to where the drone was when it was measured."""
    f = f"{HERE}/bags/scans/{name}.npz"
    if not os.path.exists(f):
        turn = Slerp(E[:, 0], R.from_quat(E[:, 4:8])); place = lambda t: np.array([np.interp(t, E[:, 0], E[:, c]) for c in (1, 2, 3)]); T, out = [], []
        for n, m in enumerate(read(name, "/lidar/points", PointCloud2)):
            t = secs(m.header); te = t + 0.1; i = np.searchsorted(E[:, 0], te - 1e-3)
            if n % 5 or t < E[0, 0] or i >= len(E): continue
            a = np.frombuffer(bytes(m.data), np.dtype(dict(names=["x", "y", "z", "time"], formats=["<f4"] * 4, offsets=[0, 4, 8, 16], itemsize=m.point_step))); p = np.column_stack([a["x"], a["y"], a["z"]]).astype(float)
            far = np.linalg.norm(p, axis=1); ok = np.isfinite(far) & (far > .4) & (far < 30); p, k = p[ok] + [0, 0, .13], np.round(a["time"][ok] / .005).astype(int); w = np.empty_like(p)
            for u in np.unique(k): w[k == u] = turn(min(t + u * .005, E[-1, 0])).apply(p[k == u]) + place(t + u * .005)
            q = R.from_quat(E[i, 4:8]).inv().apply(w - E[i, 1:4]); out.append(q[np.unique(np.floor(q / .1).astype(np.int64) @ [1, 4096, 4096 ** 2], return_index=True)[1]].astype(np.float32)); T.append(i)
        os.makedirs(os.path.dirname(f), exist_ok=True); np.savez(f, row=np.array(T), n=np.array([len(o) for o in out]), pts=np.concatenate(out))
    d = np.load(f); return d["row"], np.r_[0, np.cumsum(d["n"])], d["pts"]


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--slip", type=float, default=0); ap.add_argument("--turn", type=float, default=0, help="adds a heading drift (degrees), growing over 60 s from 30%% of the flight, like the one in the live val_00 search"); ap.add_argument("--tag", default=""); a, ros = ap.parse_known_args(); t0 = time.time()
    tag = f"_{a.tag}" if a.tag else ""; E = np.loadtxt(f"{HERE}/runs/{a.name}{tag}_lio.csv", delimiter=",", skiprows=1); row, off, pts = scans(a.name, E)
    if a.turn:                                                              # FAST-LIO2's heading drifts: every later step is turned, and so is the drone (its scans turn with it)
        th = np.radians(a.turn) * np.clip((E[:, 0] - E[int(.3 * len(E)), 0]) / 60, 0, 1); d = np.diff(E[:, 1:3], axis=0); c, s_ = np.cos(th[1:]), np.sin(th[1:])
        E[1:, 1:3] = E[0, 1:3] + np.cumsum(np.column_stack([c * d[:, 0] - s_ * d[:, 1], s_ * d[:, 0] + c * d[:, 1]]), axis=0)
        E[:, 4:8] = (R.from_euler("z", th) * R.from_quat(E[:, 4:8])).as_quat()
    if a.slip: s = np.clip((E[:, 0] - E[int(.6 * len(E)), 0]) / 60, 0, 1) * a.slip; E[:, 2] += .9 * s; E[:, 1] += .4 * s
    RG = [(secs(m.header), m.range) for m in read(a.name, "/rangefinder/range", Range)]
    yaw_of = lambda q: float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
    T = np.array([(secs(m.header), m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z, yaw_of(m.pose.pose.orientation)) for m in read(a.name, "/ground_truth/odom", Odometry)])
    rclpy.init(args=ros + ["--ros-args", "--log-level", "error"]); node = N.FloorManagerNode(None); out = []; node.odom_pub = type("P", (), {"publish": lambda _, m: out.append((m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z, yaw_of(m.pose.pose.orientation)))})()
    def stamp(h, t): h.stamp.sec = int(t); h.stamp.nanosec = int(round((t - int(t)) * 1e9))
    ri = nx = 0; slow = []
    for i, e in enumerate(E):
        while ri < len(RG) and RG[ri][0] <= e[0] + .05: node.ranges.append(RG[ri]); ri += 1
        m = Odometry(); stamp(m.header, e[0]); p, q = m.pose.pose.position, m.pose.pose.orientation; p.x, p.y, p.z = map(float, e[1:4]); q.x, q.y, q.z, q.w = map(float, e[4:8]); node.on_lio(m)
        if nx < len(row) and i == row[nx]:
            w = (R.from_quat(e[4:8]).apply(pts[off[nx]:off[nx + 1]]) + e[1:4]).astype("<f4"); c = PointCloud2(); stamp(c.header, e[0]); c.point_step, c.width, c.height = 12, len(w), 1
            c.fields = [PointField(name=n, offset=4 * j, datatype=7, count=1) for j, n in enumerate("xyz")]; c.data = w.tobytes(); s = time.perf_counter(); node.on_cloud(c); slow.append(time.perf_counter() - s); nx += 1
    O = np.array(out); L = np.array(json.load(open(f"{HERE}/../building/worlds/{a.name}.json"))["levels"]); P = np.column_stack([np.interp(E[:, 0], T[:, 0], T[:, c]) for c in (1, 2, 3)]); fl = np.clip(np.searchsorted(L, P[:, 2] + .5, side="right") - 1, 0, len(L) - 1)
    def score(A): d = A - A[0] - (P - P[0]); e = np.linalg.norm(d, axis=1); return " ".join(f"{np.sqrt((e[fl == k] ** 2).mean()):.2f}" for k in range(len(L))), np.hypot(d[:, 0], d[:, 1])
    ty = np.unwrap(T[:, 4]); hy = O[:, 3] - np.interp(E[:, 0], T[:, 0], ty); hy = np.degrees((hy - hy[0] + np.pi) % (2 * np.pi) - np.pi); O = O[:, :3]   # heading error, from the start
    (x, sx), (y, sy) = score(np.column_stack([E[:, 1:3], O[:, 2]])), score(O); lc = node.lc
    K = np.array(lc.t); tk = np.column_stack([np.interp(K, T[:, 0], T[:, c]) for c in (1, 2)]); er = [np.hypot(*(z[:2] - (tk[k] - tk[j]))) for j, k, z, _, _ in lc.loops] or [0]      # drone always faced the same way in these flights
    print(f"{a.name} slip {a.slip} turn {a.turn}: ATE per floor without loops [{x}] with [{y}] | sideways worst {sx.max():.2f} -> {sy.max():.2f}, at the end {sx[-1]:.2f} -> {sy[-1]:.2f} m | matches {len(lc.loops)} of {lc.tried}, "
          f"error typical {np.median(er):.3f} worst {max(er):.2f} m | heading worst {np.abs(hy).max():.2f} deg, wall headings {lc.walls_used} | keyframes {len(K)}, slowest step {1e3 * max(slow):.0f} ms | {time.time() - t0:.0f} s")
    json.dump(dict(name=a.name, tag=a.tag, slip=a.slip, ate_without=[float(v) for v in x.split()], ate_with=[float(v) for v in y.split()], side_without=float(sx.max()), side_with=float(sy.max()),
                   end_without=float(sx[-1]), end_with=float(sy[-1]), loops=len(lc.loops), heading_worst=float(np.abs(hy).max())), open(f"{HERE}/runs/{a.name}{tag}_replay.json", "w"), indent=1)
