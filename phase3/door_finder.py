"""Find a doorway in the LiDAR scan and measure where its middle really is, as seen from the drone.

Why: the drone's own position can be 10-30 cm wrong (issues_faced.md #34: val_00 hit a door frame), but the door's two edges are right
in front of it. So the pilot stops 0.9 m in front of each door, measures the door's middle with the LiDAR, slides sideways by the
difference and only then flies through. A position error along the wall then no longer matters at doors.

   find(points, pos, yaw, door, floor_z) -> (result, reason)
     points  LiDAR scan(s) in the drone's body frame (x forward, y left, z up; the LiDAR sits 13 cm above the body centre)
     pos     where the drone believes it is (building frame: x east, y north, z up); yaw = which way it believes it faces
     door    the door from the building file: axis (the wall is across this axis), at (the wall's position), centre, width
     result  dict(shift = [dx, dy] to add to the doorway waypoints, along = the same as one number along the wall, width = measured opening)
             or None, and reason says why (then the pilot flies the plan as it is)

How it finds the door, in the drone's own view of the building:
  1. Keep the points between 0.9 m and 1.8 m above the floor and near the door. Not higher: the wall above the door starts at 2.10 m,
     and when the drone tilts while stopping or its height is a little off, those points slip into the opening and split it.
  2. The wall face on the drone's side = the most common distance of the points beside the door.
  3. Take the points on that face, sort them along the wall: the doorway is the gap with no points. Its middle is the real door middle.
  4. Accept it only if the gap is as wide as the door should be (within 15 cm) and the shift is under 35 cm.

Offline check on a recorded flight (no simulator):  python3 door_finder.py val_00 [--error 0.25] [--yaw-error 2]
   At every spot where the recorded drone stood 0.9 m in front of a door, gives the finder a position that is --error metres wrong along
   the wall (left and right in turn) and checks that the drone would then really fly through the door's middle ("left over" = how far off)."""
import argparse, json, math, os
import numpy as np

LIDAR_Z, MAX_SHIFT, WIDTH_TOL = 0.13, 0.35, 0.15
HERE = os.path.dirname(os.path.abspath(__file__))


def points(msg):
    """x, y, z of a PointCloud2 from our LiDAR, without empty returns and without the drone's own body."""
    a = np.frombuffer(bytes(msg.data), np.dtype(dict(names=["x", "y", "z"], formats=["<f4"] * 3, offsets=[0, 4, 8], itemsize=msg.point_step)))
    p = np.column_stack([a["x"], a["y"], a["z"]]).astype(float); r = np.linalg.norm(p, axis=1)
    return p[np.isfinite(r) & (r > 0.3) & (r < 10)]


def find(pts, pos, yaw, door, floor_z):
    c, s = math.cos(yaw), math.sin(yaw)
    w = np.column_stack([pos[0] + c * pts[:, 0] - s * pts[:, 1], pos[1] + s * pts[:, 0] + c * pts[:, 1], pos[2] + LIDAR_Z + pts[:, 2]])
    ax = door["axis"]; n, t = np.eye(2)[ax], np.eye(2)[1 - ax]                  # n: across the wall, t: along the wall
    mid = np.zeros(2); mid[ax], mid[1 - ax] = door["at"], door["centre"]        # where the door's middle should be
    side = 1.0 if (np.asarray(pos[:2]) - mid) @ n > 0 else -1.0                 # which side of the wall the drone is on
    u = (w[:, :2] - mid) @ n * side                                             # distance from the wall line, towards the drone
    v = (w[:, :2] - mid) @ t                                                    # along the wall, 0 = the planned door middle
    half = door["width"] / 2
    keep = (w[:, 2] > floor_z + 0.9) & (w[:, 2] < floor_z + 1.8) & (np.abs(v) < half + 0.9) & (u > -0.4) & (u < 0.6)
    u, v = u[keep], v[keep]
    beside = np.abs(v) > half + 0.1
    if beside.sum() < 30: return None, f"only {beside.sum()} wall points beside the door"
    hist, edges = np.histogram(u[beside], bins=np.arange(-0.4, 0.62, 0.02))
    face = edges[hist.argmax()] + 0.01; face = float(np.median(u[beside & (np.abs(u - face) < 0.03)]))
    band = np.sort(v[np.abs(u - face) < 0.05])                                  # points on the wall face, in order along the wall
    if len(band) < 40: return None, f"only {len(band)} points on the wall face"
    gaps = np.nonzero(np.diff(band) > 0.4)[0]
    if not len(gaps): return None, "no opening in the wall"
    lo, hi = min(((band[i], band[i + 1]) for i in gaps), key=lambda g: abs(g[0] + g[1]))   # the opening nearest the planned middle
    width, along = float(hi - lo), float((lo + hi) / 2)
    if abs(width - door["width"]) > WIDTH_TOL: return None, f"opening is {width:.2f} m wide, the door should be {door['width']:.2f} m"
    if abs(along) > MAX_SHIFT: return None, f"door middle is {along:+.2f} m off the plan, more than {MAX_SHIFT} m: not trusted"
    return dict(shift=(along * t).tolist(), along=along, width=width, wall_face=face), "ok"


if __name__ == "__main__":
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2
    ap = argparse.ArgumentParser(); ap.add_argument("name"); ap.add_argument("--error", type=float, default=0.25); ap.add_argument("--yaw-error", type=float, default=0); a = ap.parse_args()
    plan = json.load(open(f"{HERE}/../building/worlds/{a.name}.json")); levels = plan["levels"]
    def reader(topic):
        r = SequentialReader(); r.open(StorageOptions(uri=f"{HERE}/bags/{a.name}", storage_id="sqlite3"), ConverterOptions("", "")); r.set_filter(StorageFilter(topics=[topic])); return r
    r = reader("/ground_truth/odom"); T = []
    while r.has_next():
        _, data, tb = r.read_next(); m = deserialize_message(data, Odometry); p, q = m.pose.pose.position, m.pose.pose.orientation
        T.append((tb, m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, p.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))))
    T = np.array(T); k = np.searchsorted(T[:, 1], T[:, 1] - 0.5).clip(0); speed = np.linalg.norm(T[:, 2:5] - T[k, 2:5], axis=1) / np.maximum(T[:, 1] - T[k, 1], 0.1)
    visits = []                                                                 # (door, bag time) where the drone stood still 0.9 m in front of it
    for d in plan["doors"]:
        ax = d["axis"]; dn = T[:, 2 + ax] - d["at"]; dt = T[:, 3 - ax] - d["centre"]
        ok = (np.abs(np.abs(dn) - 0.9) < 0.1) & (np.abs(dt) < 0.1) & (np.abs(T[:, 4] - levels[d["floor"]] - 1.25) < 0.3) & (speed < 0.15) & (T[:, 1] > T[0, 1] + 5)
        i = np.nonzero(ok)[0]
        for g in np.split(i, np.nonzero(np.diff(T[i, 1]) > 3)[0] + 1) if len(i) else []: visits.append((d, int(T[g[len(g) // 2], 0])))
    visits.sort(key=lambda x: x[1]); r = reader("/lidar/points"); rows = []
    print(f"{a.name}: {len(visits)} stops in front of a door. Position made {a.error:.2f} m wrong along the wall (left/right in turn), heading {a.yaw_error:.1f} deg wrong.")
    print(f"{'door':5} {'width':>6} {'error given':>12} {'measured':>9} {'left over':>10} {'opening':>8}  ")
    for j, (d, tb) in enumerate(visits):
        r.seek(tb); msg = deserialize_message(r.read_next()[1], PointCloud2); ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        i = min(np.searchsorted(T[:, 1], ts), len(T) - 1); e = a.error * (1 if j % 2 == 0 else -1); t = np.eye(2)[1 - d["axis"]]
        pos = T[i, 2:5].copy(); pos[:2] += e * t; yaw = T[i, 5] + math.radians(a.yaw_error) * (1 if j % 2 == 0 else -1)
        res, why = find(points(msg), pos, yaw, d, levels[d["floor"]])
        if res:                                                                 # where the drone would really end up: its target is in its own (wrong) frame
            D = np.zeros(2); D[d["axis"]], D[1 - d["axis"]] = d["at"], d["centre"]; aim = D + np.array(res["shift"]) - pos[:2]; c, s = math.cos(T[i, 5] - yaw), math.sin(T[i, 5] - yaw)
            left = float((T[i, 2:4] + np.array([c * aim[0] - s * aim[1], s * aim[0] + c * aim[1]]) - D) @ t); rows.append(left)
            print(f"{d['id']:5} {d['width']:>6.2f} {e:>+12.2f} {res['along']:>+9.3f} {left:>+10.3f} {res['width']:>8.2f}")
        else: print(f"{d['id']:5} {d['width']:>6.2f} {e:>+12.2f}   not found: {why}")
    L = np.abs(rows)
    print(f"\nfound {len(rows)} of {len(visits)}; left over after the correction: typical {np.median(L) * 100:.1f} cm, worst {L.max() * 100:.1f} cm" if len(rows) else "\nfound none")
    print("PASS" if len(rows) == len(visits) and len(rows) and L.max() < 0.05 else "FAIL", "(pass = every door found and less than 5 cm left over)")
