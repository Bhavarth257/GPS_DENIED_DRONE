"""Live frontier exploration: the drone decides itself where to fly on one floor, on its own position, through the safety filter.
   python3 explore_fly.py ../building/worlds/val_04.json [--minutes 6] [--out result.json]

Needs the same stack as an own-position flight: simulator started with --own-position, FAST-LIO2, floor_manager_node.py, to_px4.py.
The chain, all in this program:   LiDAR + our position -> map (mapper.py) -> next frontier (explore.py) -> safety filter -> PX4
Starts outside at the building's start mark, takes off, explores floor 0 inside the building's outline (the operator's geofence),
then plans the way back to the start mark through the map and lands. The true position from the simulator is used only to measure (gap to the walls, how
wrong our position is) and to stop the test if our position is more than 0.6 m wrong."""
import argparse, json, math, os, socket, sys, threading, time
import numpy as np, rclpy
from nav_msgs.msg import Odometry
from pymavlink import mavutil
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32, Int32
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, f"{HERE}/../building")
import layout as BL, mapper as MP, explore as EX, safety_filter as SF

ap = argparse.ArgumentParser(); ap.add_argument("building"); ap.add_argument("--minutes", type=float, default=6); ap.add_argument("--out"); a, ros_args = ap.parse_known_args()
d = json.load(open(a.building)); X0, Y0, X1, Y1 = d["footprint"]; OFF = np.array([*d["entry"]["start"][:2], 0.227])   # /drone/odom frame -> building (= PX4) frame
V, M = 0.6, mavutil.mavlink

# ---- ROS: LiDAR, our position, floor -> the map (two scans a second)
rclpy.init(args=ros_args); node = rclpy.create_node("explore_fly"); mp = MP.Mapper(); S = dict(scan=None, odom=None, floor=None, level=None, last=0.0)
def on_scan(m):
    S["scan"] = m; t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9; o = S["odom"]
    if o is None or S["floor"] is None or S["level"] is None or t - S["last"] < 0.5: return
    p, q = o.pose.pose.position, o.pose.pose.orientation; pos = np.array([p.x, p.y, p.z]) + OFF; level = S["level"] + OFF[2]
    if abs(pos[2] - level - BL.FLY) > 0.4: return                                # not at flight height: taking off or landing
    S["last"] = t; rot = Rotation.from_quat([q.x, q.y, q.z, q.w]); P = MPpoints(m) + [0, 0, 0.13]
    with lock: mp.add(rot.apply(P) + pos, pos + rot.apply([0, 0, 0.13]), S["floor"], level); mp.here(pos, S["floor"])
def MPpoints(m):
    at = {f.name: f.offset for f in m.fields}; x = np.frombuffer(bytes(m.data), np.dtype(dict(names=["x", "y", "z"], formats=["<f4"] * 3, offsets=[at[c] for c in "xyz"], itemsize=m.point_step)))
    p = np.column_stack([x["x"], x["y"], x["z"]]).astype(float); r = np.linalg.norm(p, axis=1); return p[np.isfinite(r) & (r > 0.3) & (r < 30)]
lock = threading.Lock()
node.create_subscription(PointCloud2, "/lidar/points", on_scan, 5); node.create_subscription(Odometry, "/drone/odom", lambda m: S.__setitem__("odom", m), 20)
node.create_subscription(Int32, "/drone/floor", lambda m: S.__setitem__("floor", m.data), 5); node.create_subscription(Float32, "/drone/floor_height", lambda m: S.__setitem__("level", m.data), 5)
spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True); spin.start()

# ---- true position (only to measure) and PX4
truth = []; alive = True
def listen():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); s.bind(("127.0.0.1", 14600)); s.settimeout(1)
    while alive:
        try: truth.append(json.loads(s.recv(400)))
        except socket.timeout: pass
threading.Thread(target=listen, daemon=True).start()
mav = mavutil.mavlink_connection("udpin:0.0.0.0:14540"); mav.wait_heartbeat(timeout=60); local = att = None; notes = []
def pump():
    global local, att
    while (g := mav.recv_match(blocking=False)) is not None:
        k = g.get_type()
        if k == "LOCAL_POSITION_NED": local = np.array([g.y, g.x, -g.z])
        elif k == "ATTITUDE": att = g
        elif k == "STATUSTEXT": notes.append(g.text); print("  PX4:", g.text, flush=True)
now = lambda: truth[-1][0]; last = [0.0]; wrong = []
def send(p, v=(0, 0)):
    """One target per simulated step: position p (east, north, up) with velocity v (east, north) as feed-forward, nose kept east."""
    while not truth or truth[-1][0] == last[0]: time.sleep(.001)
    last[0] = truth[-1][0]; pump(); err = float(np.linalg.norm(local - truth[-1][1:4])); wrong.append(err)
    if err > .6: raise RuntimeError(f"own position is {err:.2f} m wrong: test ended")
    mav.mav.set_position_target_local_ned_send(0, mav.target_system, mav.target_component, M.MAV_FRAME_LOCAL_NED, 0b100111000000, p[1], p[0], -p[2], v[1], v[0], 0, 0, 0, 0, math.pi / 2, 0)

res = dict(name=d["name"], ok=False); log = []; fixes = 0
try:
    t = time.time()
    while (local is None or att is None or not truth) and time.time() - t < 60: pump(); time.sleep(.05)
    start = np.array([*d["entry"]["start"][:2], .227]); t = time.time()
    while np.linalg.norm(local - start) > .15 and time.time() - t < 60: pump(); time.sleep(.05)
    assert np.linalg.norm(local - start) < .15, "PX4 does not have our own position (FAST-LIO2, floor_manager_node.py, to_px4.py running?)"
    home = local.copy(); z = d["levels"][0] + BL.FLY; t = time.time()
    while not mav.motors_armed():
        assert time.time() - t < 90, "could not arm"
        for _ in range(60): send(home + [0, 0, .02])
        mav.mav.command_long_send(mav.target_system, mav.target_component, M.MAV_CMD_DO_SET_MODE, 0, 1, 6, 0, 0, 0, 0, 0)
        mav.mav.command_long_send(mav.target_system, mav.target_component, M.MAV_CMD_COMPONENT_ARM_DISARM, 0, 1, 0, 0, 0, 0, 0, 0)
        for _ in range(40): send(home + [0, 0, .02])
    t0 = now(); n0 = len(truth); tgt = np.array([*home[:2], z])
    while abs(local[2] - z) > .1 and now() - t0 < 25: send(tgt)
    print("took off; exploring floor 0", flush=True)
    while S["floor"] is None or 0 not in mp.floors: send(tgt)
    ex = EX.Explorer(mp, 0, (X0, Y0, X1, Y1)); path = goal = None; tp = -9.0; best = (9.0, now())
    while now() - t0 < a.minutes * 60:
        pos = local[:2].copy()
        if path is None or now() - tp > 3.0 or not path:
            with lock: path = ex.plan(np.array([*pos, z]))
            tp = now()
            if path is None: print("no frontier left", flush=True); break
            path = [np.array(p) for p in path[1:]] or [pos]
            if goal is None or np.linalg.norm(path[-1] - goal) > .3: goal = path[-1]; best = (np.linalg.norm(goal - pos), now())   # a new goal: start the stuck clock
        while path and np.linalg.norm(path[0] - pos) < .15: path.pop(0)
        if not path: send(np.array([*pos, z])); path = None; continue          # nothing left on this path: hold still (PX4 lands if the commands stop) and plan again
        dv = path[0] - pos; want = dv / max(np.linalg.norm(dv), 1e-6) * min(V, 2 * np.linalg.norm(dv))
        yaw = math.pi / 2 - att.yaw; m = S["scan"]; obs = np.zeros((0, 2))
        if m is not None: b = SF.body_points(MPpoints(m)); obs = b @ np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])
        safe, info = SF.safe_velocity(want, obs); fixes += info["changed"] > .05
        tgt = np.array([*(pos + safe * 0.4), z]); send(tgt, safe)
        g = np.linalg.norm(path[-1] - pos)
        if g < best[0] - .1: best = (g, now())
        elif now() - best[1] > 8: ex.done.append(tuple(goal)); path = goal = None; print("  goal not reachable, crossed off", flush=True)   # stuck: give up this goal
        if len(log) == 0 or now() - log[-1][0] > 30:
            with lock: g0 = mp.floors[0]; seen = float(g0.known_free(EX.PLAN_LOW).sum() * MP.RES ** 2)
            log.append((now(), seen)); print(f"  {now() - t0:.0f} s: {seen:.0f} m2 seen free, {len(ex.done)} goals crossed off, filter stepped in {fixes} times", flush=True)
    print("flying home", flush=True)
    with lock: back = ex.route(np.array([*local[:2], z]), home[:2]) or []
    for p in back[1:]:
        t1 = now()
        while np.linalg.norm(local[:2] - p) > .25 and now() - t1 < 15:
            pos = local[:2]; dv = p - pos; want = dv / max(np.linalg.norm(dv), 1e-6) * min(V, 2 * np.linalg.norm(dv)); yaw = math.pi / 2 - att.yaw; m = S["scan"]
            obs = SF.body_points(MPpoints(m)) @ np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]]) if m is not None else np.zeros((0, 2))
            safe, _ = SF.safe_velocity(want, obs); send(np.array([*(pos + safe * 0.4), z]), safe)
    t1 = now()
    while np.linalg.norm(local[:2] - home[:2]) > .15 and now() - t1 < 15: send(np.array([*home[:2], z]))
    mav.mav.command_long_send(mav.target_system, mav.target_component, M.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0); t1 = now()
    while mav.motors_armed() and now() - t1 < 25: pump(); time.sleep(.05)
    n1 = len(truth); res["landed"] = not mav.motors_armed(); res["ok"] = res["landed"]
except (RuntimeError, AssertionError) as e:
    res["error"] = str(e); print("STOPPED:", e, flush=True); n1 = len(truth)
alive = False
T = np.array(truth[n0:n1] if "n0" in dir() else truth)[::4]; sp = BL.Space(d)
if len(T):
    PROPS = np.array([[sx * .174, sy * .174, .06] for sx in (1, -1) for sy in (1, -1)]); P = (Rotation.from_quat(T[:, 4:8]).as_matrix() @ PROPS.T).transpose(0, 2, 1) + T[:, None, 1:4]
    gap = np.stack([sp.distance(P[:, i], .20, .12) for i in range(4)], 1).min(1) - .127; fly = T[:, 3] > .6; res["smallest_gap_m"] = round(float(gap[fly].min()), 3) if fly.any() else None
    res["touched"] = bool(fly.any() and gap[fly].min() <= 0)
    res["ok"] = res.get("ok", False) and not res["touched"]
with lock:
    if 0 in mp.floors:                                                          # how much of floor 0 is really seen, against the real building
        g = mp.floors[0]; f = g.known_free(EX.PLAN_LOW); real = sp.grid(0, BL.BAND) > 0; ii, jj = np.nonzero(real); x, y = sp.x0 + (ii + .5) * sp.RES, sp.y0 + (jj + .5) * sp.RES; m = (x > X0) & (x < X1) & (y > Y0) & (y < Y1)
        c = g.ij(np.column_stack([x[m], y[m]])); res["floor0_seen"] = round(float(f[c[:, 0], c[:, 1]].mean()), 3)
res.update(explore_s=round(log[-1][0] - t0) if log else 0, filter_interventions=fixes, own_position_error_m=dict(typical=round(float(np.median(wrong)), 3), worst=round(max(wrong), 3)) if wrong else None, px4=notes[-5:])
print(json.dumps(res)); print("PASS" if res["ok"] else "FAIL")
if a.out: json.dump(res, open(a.out, "w"), indent=1)
rclpy.shutdown(); spin.join(3)                                              # wait for the ROS thread, else Python crashes on exit
