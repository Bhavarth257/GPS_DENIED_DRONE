"""Fly back and forth and turn in the test room, then find each sensor's time error by comparing it with the true motion.
   python3 check_timing.py   (needs ./start.sh x500 --sensors --world room)"""
import sys, threading, time
import numpy as np, rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, PointCloud2, Range
from pymavlink import mavutil
P = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("i", "<f4"), ("t", "<f4"), ("ring", "<u2"), ("pad", "<u2")])
M = mavutil.mavlink; st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
rclpy.init(); n = rclpy.create_node("check_timing"); got = {k: [] for k in ("lidar", "depth", "range", "odom")}
for k, ty, to in (("lidar", PointCloud2, "/lidar/points"), ("depth", Image, "/camera/aligned_depth_to_color/image_raw"), ("range", Range, "/rangefinder/range"), ("odom", Odometry, "/ground_truth/odom")):
    n.create_subscription(ty, to, got[k].append, 200)
done = threading.Event(); spin = threading.Thread(target=lambda: [rclpy.spin_once(n, timeout_sec=.05) for _ in iter(done.is_set, True)]); spin.start()
def fail(msg): done.set(); spin.join(); sys.exit(msg)
m = mavutil.mavlink_connection("udpin:0.0.0.0:14540"); m.wait_heartbeat(timeout=60)
while not got["odom"]: time.sleep(.1)
now = lambda: st(got["odom"][-1])
lp = m.recv_match(type="LOCAL_POSITION_NED", blocking=True, timeout=30) or fail("no position")
x0, y0, z0 = lp.x, lp.y, lp.z      # all targets are relative to where the drone stands
def go(n_, e, up, yaw):
    m.mav.set_position_target_local_ned_send(0, m.target_system, m.target_component, 1, 0b100111111000, x0 + n_, y0 + e, z0 - up, 0, 0, 0, 0, 0, 0, yaw, 0)
    while m.recv_match(blocking=False): pass
    time.sleep(.04)
cmd = lambda c, *p: m.mav.command_long_send(m.target_system, m.target_component, c, 0, *(list(p) + [0] * (7 - len(p))))
E90 = np.pi / 2      # yaw 90 deg from north = facing east = world +x
t = time.time()
while not m.motors_armed():
    if time.time() - t > 90: fail("could not arm")
    for _ in range(25): go(0, 0, 1.2, E90)
    cmd(M.MAV_CMD_DO_SET_MODE, 1, 6); cmd(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
    for _ in range(12): go(0, 0, 1.2, E90)
t = now()
while now() - t < 9: go(0, 0, 1.2, E90)
t_fly = now()
while (s := now() - t_fly) < 24: go(0, 1.2 * np.sin(2 * np.pi * s / 6) if s < 18 else 0, 1.2, E90 + (0 if s < 12 else .5 * np.sin(2 * np.pi * (s - 12) / 5)))
t_end = now(); t = now()
cmd(M.MAV_CMD_NAV_LAND)
while m.motors_armed() and now() - t < 25:
    while m.recv_match(blocking=False): pass
    time.sleep(.05)
landed = not m.motors_armed(); done.set(); spin.join()
o = got["odom"]; T = np.array([st(a) for a in o]); pos = np.array([[a.pose.pose.position.x, a.pose.pose.position.y, a.pose.pose.position.z] for a in o]); q = np.array([[a.pose.pose.orientation.x, a.pose.pose.orientation.y, a.pose.pose.orientation.z, a.pose.pose.orientation.w] for a in o])
from scipy.spatial.transform import Rotation, Slerp
if np.ptp(pos[:, 0]) < 1.5: sys.exit(f"FAILED: the drone did not fly (moved only {np.ptp(pos[:, 0]):.2f} m)")
sl = Slerp(T, Rotation.from_quat(q)); pa = lambda t: np.stack([np.interp(t, T, pos[:, i]) for i in range(3)], -1)
print(f"landed {landed}; true x range {pos[:,0].min():.2f}..{pos[:,0].max():.2f} m; {len(got['lidar'])} scans, {len(got['depth'])} depth images")
def wall_error(pts, ts, shift):
    """Put points into the room with the true pose at time+shift; return distance from the nearest of the 6 room faces."""
    t = np.clip(ts + shift, T[0], T[-1]); w = sl(t).apply(pts) + pa(t)
    d = np.min(np.stack([abs(w[:, 0] - 4), abs(w[:, 0] + 4), abs(w[:, 1] - 3), abs(w[:, 1] + 3), abs(w[:, 2]), abs(w[:, 2] - 3)]), 0)
    return np.mean(np.minimum(d, .3))
L, Lt, D, Dt = [], [], [], []
for s in got["lidar"]:
    if not t_fly < st(s) < t_end: continue
    p = np.frombuffer(bytes(s.data), P)[::40]; L.append(np.stack([p["x"], p["y"], p["z"]], 1) + [0, 0, .13]); Lt.append(st(s) + p["t"].astype(float))
v, u = np.mgrid[4:360:24, 4:640:24]; f = 337.2
for s in got["depth"]:
    if not t_fly < st(s) < t_end: continue
    z = np.frombuffer(bytes(s.data), "<u2").reshape(360, 640)[v, u] / 1000.; ok = z > 0
    D.append(np.stack([z, -(u - 320) / f * z, -(v - 180) / f * z], -1)[ok] + [.12, 0, -.06]); Dt.append(np.full(ok.sum(), st(s)))
for name, X, Xt in (("LiDAR", L, Lt), ("Camera depth", D, Dt)):
    X, Xt = np.concatenate(X), np.concatenate(Xt); S = np.arange(-.15, .151, .005); e = np.array([wall_error(X, Xt, s) for s in S]); b = S[e.argmin()]
    print(f"{name}: best time shift {b*1000:+.0f} ms (error there {e.min()*100:.1f} cm, with no shift {e[np.abs(S).argmin()]*100:.1f} cm)")

S = np.arange(-.12, .121, .01); each = []
for X, t in zip(D, Dt):
    if len(t) == 0: continue
    i = np.searchsorted(T, t[0]); i = min(max(i, 3), len(T) - 4); v = np.linalg.norm(pos[i + 3] - pos[i - 3]) / (T[i + 3] - T[i - 3])
    if v > .8: each.append(S[np.argmin([wall_error(X, t, s) for s in S])])
each = np.array(each) * 1000; print(f"Camera, each fast-moving image alone ({len(each)}): median shift {np.median(each):+.0f} ms, 5-95% {np.percentile(each, 5):+.0f}..{np.percentile(each, 95):+.0f} ms; images off by more than 45 ms: {np.mean(abs(each) > 45) * 100:.0f}%")
