"""Fly the whole tour of a building (every door, every stairwell) and measure how close the drone came to anything.
   python3 fly_building.py building.json [--look] [--out result.json] [--own] [--centre] [--search S] [--hover S] [--steps N] [--stop-at 5,12 --stop-for 45]
The simulator must be running with --building building.json. --look turns the nose towards the way it flies.
--hover S: only take off, hold S seconds and land.   --steps N: fly the first N steps, come back the same way and land.
--stop-at: hover this long after these steps, to see whether the drone keeps its place.
Without --own the position comes from the simulator ("teleop" check of the building).
With --own the drone steers by its own position (FAST-LIO2 + floor manager + loop closure, sent by phase3/to_px4.py; simulator started with --own-position).
The true position is then used only to measure: the clock, the gap to the walls, and to end the test if the estimate is more than 0.6 m wrong.
--centre: in front of each door, find the door's middle in the LiDAR scan (phase3/door_finder.py), slide sideways onto it, then go through.
--search S: search the building: in every room fly to its look spots (route.py) and turn once at each, taking S simulated seconds per turn,
            so the camera (87 degrees wide) sees the whole room. Run phase3/person_node.py alongside to find the people."""
import argparse, json, math, os, socket, sys, threading, time
import numpy as np
from pymavlink import mavutil
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import layout as L, route as R
from scipy.spatial.transform import Rotation

ap = argparse.ArgumentParser(); ap.add_argument("building"); ap.add_argument("--look", action="store_true"); ap.add_argument("--out"); ap.add_argument("--own", action="store_true"); ap.add_argument("--hover", type=float, default=0); ap.add_argument("--steps", type=int, default=0); ap.add_argument("--stop-at", default=""); ap.add_argument("--stop-for", type=float, default=45); ap.add_argument("--centre", action="store_true"); ap.add_argument("--search", type=float, default=0); a = ap.parse_args()
d = json.load(open(a.building)); steps, info = R.Planner(d, search=a.search > 0).tour()
if a.hover: steps = steps[:1]
if a.steps:                                         # out and back: a step backwards goes through the same door or stairs
    out = steps[:a.steps + 1]; steps = out + [{**out[i], "p": out[i - 1]["p"]} for i in range(len(out) - 1, 0, -1)]
print(d["name"], info, flush=True)
M = mavutil.mavlink; ACC = 0.9; PROPS = np.array([[sx * .174, sy * .174, .06] for sx in (1, -1) for sy in (1, -1)]); PROP_R = .127

# ---- true state from the simulator
truth = []; alive = True
def listen():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); s.bind(("127.0.0.1", 14600)); s.settimeout(1)
    while alive:
        try: truth.append(json.loads(s.recv(400)))
        except socket.timeout: pass
threading.Thread(target=listen, daemon=True).start()
scans = []                                          # newest LiDAR scans (wall clock, message), for --centre
if a.centre:
    import rclpy; from sensor_msgs.msg import PointCloud2
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "phase3")); import door_finder as DF
    rclpy.init(); ros = rclpy.create_node("pilot_doors")
    def on_scan(msg): scans.append((time.time(), msg)); del scans[:-5]
    ros.create_subscription(PointCloud2, "/lidar/points", on_scan, 5); spin = threading.Thread(target=rclpy.spin, args=(ros,), daemon=True); spin.start()
m = mavutil.mavlink_connection("udpin:0.0.0.0:14540"); m.wait_heartbeat(timeout=60); t = time.time()
while not truth:
    time.sleep(.1)
    if time.time() - t > 30: sys.exit("FAILED: no true position from the simulator")
now = lambda: truth[-1][0]; local = None; speed = 9.0; att = None; notes = []; wrong = [0.0]
def pump():
    global local, att, speed
    while (g := m.recv_match(blocking=False)) is not None:
        k = g.get_type()
        if k == "LOCAL_POSITION_NED": local = np.array([g.y, g.x, -g.z]); speed = math.sqrt(g.vx ** 2 + g.vy ** 2 + g.vz ** 2)           # as east, north, up
        elif k == "ATTITUDE": att = g
        elif k == "STATUSTEXT": notes.append(g.text); print("  PX4:", g.text, flush=True)
def cmd(c, *p): m.mav.command_long_send(m.target_system, m.target_component, c, 0, *(list(p) + [0] * (7 - len(p))))

def pos():
    """Where the pilot believes the drone is."""
    return local if a.own else np.array(truth[-1][1:4])
def heading(): return math.pi / 2 - att.yaw if a.own else Rotation.from_quat(truth[-1][4:8]).as_euler("zyx")[0]

class Pilot:
    """Moves a target along straight lines, stopping at every waypoint, and corrects PX4's drifting position with the true one."""
    off = None; yaw = 0.0
    last = 0.0; log = []
    def send(self, p, v=(0, 0, 0), yaw=None, acc=(0, 0, 0)):
        while truth[-1][0] == self.last: time.sleep(.001)                        # one target per simulated step
        self.last = truth[-1][0]; pump(); tr = np.array(truth[-1][1:4]); err = local - tr
        if a.own:                                                                # steer by PX4's position as it is; the true one only judges
            self.off = np.zeros(3); wrong.append(float(np.linalg.norm(err)))
            if wrong[-1] > .6: raise RuntimeError(f"own position is {wrong[-1]:.2f} m wrong ({err.round(2).tolist()}): test ended")
        else: self.off = err if self.off is None else self.off + .008 * (err - self.off)
        if yaw is not None: e = (yaw - self.yaw + math.pi) % (2 * math.pi) - math.pi; self.yaw += max(-.035, min(.035, e))
        q = np.array(p) + self.off; m.mav.set_position_target_local_ned_send(0, m.target_system, m.target_component, M.MAV_FRAME_LOCAL_NED, 0b100000000000, q[1], q[0], -q[2], v[1], v[0], -v[2], acc[1], acc[0], -acc[2], math.pi / 2 - self.yaw, 0)
        self.log.append([self.last, *p, *tr, *local, *self.off, self.yaw])
    def line(self, p0, p1, vmax, yaw, exact=True):
        p0, p1 = np.array(p0), np.array(p1); D = np.linalg.norm(p1 - p0); u = (p1 - p0) / max(D, 1e-6); v = min(vmax, math.sqrt(D * ACC)); ta = v / ACC; T = D / v + ta; t0 = now()
        while (t := now() - t0) < T:
            s, w = (.5 * ACC * t * t, ACC * t) if t < ta else (D - .5 * ACC * (T - t) ** 2, ACC * (T - t)) if t > T - ta else (v * (t - ta / 2), v); self.send(p0 + u * s, u * w, yaw, u * (ACC if t < ta else -ACC if t > T - ta else 0))
            e = np.linalg.norm(pos() - (p0 + u * s))
            if e > 1.0: raise RuntimeError(f"{e:.2f} m away from where it should be")
        self.settle(p1, yaw, *((.06, .12, 8) if exact else (.20, .40, 3)))
    def settle(self, p, yaw, tol, vtol, limit):
        """Hold until the drone is really there, slow and pointing the right way."""
        t0 = now(); good = 0
        while now() - t0 < limit and good < 5:
            self.send(p, (0, 0, 0), yaw); n, b = truth[-1], truth[-6]; vel = speed if a.own else np.linalg.norm(np.array(n[1:4]) - b[1:4]) / max(n[0] - b[0], .01); tilt = heading(); e = 0 if yaw is None else abs((yaw - tilt + math.pi) % (2 * math.pi) - math.pi)
            good = good + 1 if np.linalg.norm(pos() - p) < tol and vel < vtol and e < .05 else 0

def measure(T):
    """Gap between the outermost propeller edge and the nearest surface along the true path."""
    T = np.array(T)[::2]; sp = L.Space(d); P = (Rotation.from_quat(T[:, 4:8]).as_matrix() @ PROPS.T).transpose(0, 2, 1) + T[:, None, 1:4]; g = np.stack([sp.distance(P[:, i], .20, .12) for i in range(4)], 1).min(1) - PROP_R
    fly = T[:, 3] > .6; return T[:, 0], g, fly

res = dict(name=d["name"], style=d["style"], plan=info, doors_total=len(d["doors"]), stairs_total=len(d["stairs"]) * (len(d["levels"]) - 1), doors=[], stairs=[], ok=False); log0 = None
try:
    t = time.time()
    while (local is None or att is None) and time.time() - t < 60: pump(); time.sleep(.02)
    # PX4's first attitude guess can be off for a few seconds after start (val_01): wait for it to settle.
    level = lambda: att is not None and abs(att.roll) < .17 and abs(att.pitch) < .17
    t = time.time()
    while not level() and time.time() - t < 60: pump(); time.sleep(.05)
    assert level(), "PX4 thinks the drone is tilted; not flying"
    if a.own:                                       # PX4 has our position once it agrees with the known starting spot
        start = np.array([*d["entry"]["start"][:2], .227]); t = time.time()
        while np.linalg.norm(local - start) > .15 and time.time() - t < 60: pump(); time.sleep(.05)
        assert np.linalg.norm(local - start) < .15, f"PX4 does not have our own position: it says {local.round(2).tolist()}, the start is {start.round(2).tolist()}. Are FAST-LIO2, floor_manager_node.py and to_px4.py running?"
    P = Pilot(); home = pos().copy(); t = time.time(); armed = False
    while not armed:
        assert time.time() - t < 90, "could not arm"
        for _ in range(70): P.send(home + [0, 0, .02])
        cmd(M.MAV_CMD_DO_SET_MODE, 1, 6); cmd(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        for _ in range(50): P.send(home + [0, 0, .02])
        armed = bool(m.motors_armed())
    n0 = len(truth); t_start = now(); wall = time.time(); at = steps[0]["p"]; stair = {}
    while np.linalg.norm(pos() - at) > .12 and now() - t_start < 25: P.send(at)         # take off and settle
    assert now() - t_start < 25, "did not reach take-off height"
    t = now(); held = []
    while a.hover and now() - t < a.hover: P.send(at); held.append(truth[-1][1:4])
    if held: held = np.array(held[len(held) // 5:]); res["hover_moved_m"] = round(float(np.linalg.norm(held - held.mean(0), axis=1).max()), 3); res["hover_off_target_m"] = round(float(np.linalg.norm(held.mean(0) - at)), 3)
    for i, s in enumerate(steps[1:], 1):
        dx, dy = s["p"][0] - at[0], s["p"][1] - at[1]; yaw = (round(math.atan2(dy, dx) / (math.pi / 2)) * math.pi / 2 if "door" in s or "stairs" in s else math.atan2(dy, dx)) if a.look and math.hypot(dx, dy) > .5 else (P.yaw if a.look else 0.0)
        if a.look and "door" in s: P.settle(at, yaw, .06, .12, 12)               # face the doorway first
        goal = s["p"]
        if a.centre and "door" in s:                                             # measure the door's middle, slide onto it, then go through
            t = time.time()
            while sum(w > t for w, _ in scans) < 3 and time.time() - t < 5: P.send(at, yaw=yaw)     # three fresh scans while holding still
            door = next(q for q in d["doors"] if q["id"] == s["door"]); fresh = [msg for w, msg in scans if w > t][-3:]
            found, why = DF.find(np.vstack([DF.points(msg) for msg in fresh]), pos(), heading(), door, d["levels"][door["floor"]]) if fresh else (None, "no LiDAR scans")
            res.setdefault("centring", []).append(dict(door=door["id"], width=door["width"], shift_m=round(found["along"], 3) if found else None, why=why))
            print(f"  door {door['id']} ({door['width']:.2f} m): " + (f"LiDAR says slide {found['along']:+.2f} m along the wall, opening {found['width']:.2f} m" if found else f"not centred, {why}"), flush=True)
            if found:
                dx = np.array([*found["shift"], 0.0]); P.line(at, np.array(at) + dx, .3, yaw, True); at = tuple(np.array(at) + dx); goal = tuple(np.array(goal) + dx)
        tight = any("door" in q or "stairs" in q for q in steps[i:i + 2]); P.line(at, goal, s["v"], yaw, tight); at = goal; assert m.motors_armed(), "motors stopped"
        if "look" in s:                                                          # turn once on the spot, then face the old way again
            t, y0 = now(), P.yaw
            while now() - t < a.search: P.send(at, yaw=y0 + 2 * math.pi * (now() - t) / a.search)
            P.settle(at, y0, .10, .20, 4); res["looks"] = res.get("looks", 0) + 1
        if "door" in s: res["doors"].append(s["door"])
        if "stairs" in s: stair[s["stairs"]] = stair.get(s["stairs"], 0) + 1
        if str(i) in a.stop_at.split(","):
            t = now(); H = []
            while now() - t < a.stop_for: P.send(at); H.append([*truth[-1][1:4], *local])
            H = np.array(H[len(H) // 10:]); stop = dict(step=i, at=[round(v, 1) for v in at], moved_m=round(float(np.linalg.norm(H[:, :3] - H[:, :3].mean(0), axis=1).max()), 3), position_drift_m=round(float(np.ptp(H[:, 3:5] - H[:, :2], axis=0).max()), 3)); res.setdefault("stops", []).append(stop); print("  stopped:", stop, flush=True)
        if i % 25 == 0: print(f"  step {i}/{len(steps) - 1}, {now() - t_start:.0f} s flown, speed {(now() - t_start) / (time.time() - wall):.2f}x real time", flush=True)
    res["stairs"] = sorted(stair); n1 = len(truth); res["flight_s"] = round(now() - t_start); res["real_time_factor"] = round((now() - t_start) / (time.time() - wall), 2); cmd(M.MAV_CMD_NAV_LAND); t = now()
    while m.motors_armed() and now() - t < 25: pump(); time.sleep(.05)
    res["landed"] = not m.motors_armed(); T, g, fly = measure(truth[n0:n1]); g = g[fly]; res["smallest_gap_m"] = round(float(g.min()), 3); res["touched"] = bool(g.min() <= 0); seen = set(res["doors"]); res["doors"] = len(seen)
    res["ok"] = res["landed"] and not res["touched"] and bool(a.hover or a.steps or len(seen) == len(d["doors"]) and len({s for s in stair}) >= (len(d["levels"]) - 1) * len(d["stairs"]))
except (RuntimeError, AssertionError) as e:
    res["error"] = str(e); cmd(M.MAV_CMD_NAV_LAND)
    if 'n0' in globals():
        T, g, fly = measure(truth[n0:]); res["smallest_gap_m"] = round(float(g[fly].min()), 3) if fly.any() else None; res["where"] = [round(v, 2) for v in truth[-1][1:4]]
    res["doors"] = len(set(res["doors"]))
if a.own: res["own_position_error_m"] = dict(typical=round(float(np.median(wrong)), 3), worst=round(max(wrong), 3))
alive = False; np.save(os.path.join(os.path.dirname(os.path.abspath(a.out or "x")), "pilot_log.npy"), np.array(P.log)) if "P" in globals() else None; res["px4_messages"] = notes[-10:]; print(json.dumps({k: v for k, v in res.items() if k != "px4_messages"})); print("PASS" if res["ok"] else "FAIL")
if a.out: json.dump(res, open(a.out, "w"), indent=1)
if a.centre: rclpy.shutdown(); spin.join(3)                  # stop the LiDAR thread and wait for it (else Python crashes on exit)
