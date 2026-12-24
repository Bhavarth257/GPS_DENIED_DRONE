"""The drone's onboard commander (the plan's mission manager): the one program that flies the drone.
   python3 commander.py ../building/worlds/val_04.json

It is the only program that talks to PX4, and once the drone is flying it never stops sending targets: changing what the drone
does (a "mode") only changes where the targets come from, so PX4 never sees a gap and never lands by itself.
Modes:   on ground, taking off, holding, teleop (the operator's keys), searching (the tour with a turn in every room),
         exploring (frontiers on this floor), going home (back along its own path), landing.
Commands arrive as text on /drone/command ({"text": "search floor 2"}), read by `understand()`. In Phase 4 the VLA takes the
same text instead, so the ground station does not change. Teleop keys arrive on /drone/teleop ({"vx","vy","vz","wz"}).
Both come from the ground station through the radio model (building/link_model.py), so a weak link delays or loses them.

Sends (all JSON in std_msgs/String, through the radio to the ground station):
   /drone/status     5 a second: mode, position in the building frame, floor, height, battery ...
   /drone/event      what happened: take-off, rooms searched, floor explored, replies to commands, warnings
   /drone/map_delta  the map of a floor as a small picture, every 2 simulated seconds
   /drone/setpoint   what was asked of PX4 (target, velocity, heading) and where we are, 20 a simulated second: for the demo recorder
The drone faces the way it flies (turns on the spot first), so the front camera sees where it goes.
Every horizontal move goes through the safety filter, except the tour, which keeps its tested pilot (door centring, 0.45 m planned clearance).
The simulator's true position is read only for the clock (one target per simulated step) and to warn when our position is wrong."""
import argparse, base64, json, math, os, re, socket, sys, threading, time
from collections import deque
import cv2, numpy as np, rclpy
from nav_msgs.msg import Odometry
from pymavlink import mavutil
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float32, Int32, String
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, f"{HERE}/../building")
import layout as BL, route as RT, mapper as MP, explore as EX, safety_filter as SF, door_finder as DF

M = mavutil.mavlink
ACC, V_SAFE, LOOK_S = 0.9, 0.6, 10.0          # m/s2 pilot acceleration; m/s speed with the safety filter; s per turn when searching
TELEOP = dict(vx=0.6, vy=0.5, vz=0.3, wz=0.5)  # top speeds for the keys: m/s, m/s, m/s, rad/s
ENDURANCE_S, GO_HOME_AT = 25 * 60, 15.0       # simulated battery: full flight time, and the % at which it flies home by itself at the latest
HOME_SPEED, HOME_SPARE = 0.4, 5.0             # earlier if the way home needs more: planned at 0.4 m/s (val_00: 86 m home took 180 s = 0.48 m/s), plus 5 % for landing
TURN_W, FACE_MIN, FACE_TOL = 0.8, 0.5, 0.1     # facing the way it flies (for the camera, and the VLA that learns from it): turn rad/s, shortest move
                                              # that gets a turn first (m), and how close the real heading must come (rad)
wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi
HELP = ("take off | land | hold | go home | teleop | search the building | search floor 2 | search floors 1 and 3 | "
        "resume (the last search, after a battery swap) | explore this floor | turn left | turn right 45 | turn around | rotate 360 | status")
WORDS = {"ground": 0, "zero": 0, "first": 1, "one": 1, "second": 2, "two": 2, "third": 3, "three": 3, "fourth": 4, "four": 4, "top": None}


def understand(text, floors):
    """Operator's text -> (action, argument) or (None, reply). A plain word reader for now; the VLA replaces it in Phase 4."""
    t = " " + re.sub(r"[^a-z0-9 ]", " ", text.lower()) + " "
    has = lambda *w: any(f" {x} " in t for x in w)
    if has("help", "what can you do"): return None, "I understand: " + HELP
    if has("home", "return", "come back", "fly back", "go back", "back to the start", "rtl"): return "home", None              # before "land": "come back and land" = fly home, then land there
    if has("land", "touch down"): return "land", None
    if has("hold", "stop", "hover", "wait", "pause", "freeze"): return "hold", None
    if has("teleop", "manual", "i have control", "my control"): return "teleop", None
    if has("take off", "takeoff", "launch", "lift off"): return "takeoff", None
    if has("explore"): return "explore", None
    if has("resume", "continue", "carry on", "keep going"): return "resume", None
    if has("status", "where are you", "report"): return "status", None
    if has("turn", "rotate", "spin", "look left", "look right", "look around") and not has("floor", "floors", "level", "storey", "building"):
        num = re.search(r"\b(\d{1,4})\b", t); right = has("right", "clockwise") and not has("anti clockwise", "counter clockwise")
        deg = int(num[1]) if num else 180 if has("around", "back", "half") and not has("look around") else 90 if has("left", "right") else 360
        if not 1 <= deg <= 720: return None, "I can turn between 1 and 720 degrees at a time."
        return "turn", -deg if right else deg                                    # left is positive, like the heading
    # questions and descriptions ("is anybody hurt on floor 1?") are a search only when they name the place
    asks = has("anybody", "anyone", "somebody", "someone", "people", "person", "survivors", "hurt", "injured", "trapped", "empty", "who") and has("floor", "floors", "level", "storey", "building")
    if asks or has("search", "find", "look for", "check", "sweep", "scan", "inspect"):
        nums = [int(n) for n in re.findall(r"\b(\d)(?:st|nd|rd|th)?\b", t)] + [floors - 1 if WORDS[w] is None else WORDS[w] for w in WORDS if f" {w} " in t]
        nums = sorted({n for n in nums if 0 <= n < floors})
        if has("floor", "floors", "level", "storey") and nums: return "search", nums
        return "search", list(range(floors))
    return None, f"Sorry, I don't understand '{text}' yet. Try: " + HELP


class Commander:
    def __init__(self, building):
        self.d = d = json.load(open(building)); self.name = d["name"]; self.levels = d["levels"]
        self.off = np.array([*d["entry"]["start"][:2], 0.227]); self.home = self.off.copy()     # /drone/odom frame -> building frame; the start mark
        X0, Y0, X1, Y1 = d["footprint"]; self.area = (X0, Y0, X1, Y1)
        self.map, self.lock, self.version, self.sent = MP.Mapper(), threading.Lock(), {}, {}; self.S = dict(odom=None, floor=None, level=None, last_map=0.0)
        self.scans, self.cmds, self.teleop = deque(maxlen=5), deque(), dict(vx=0, vy=0, vz=0, wz=0, wall=0.0)
        self.crumbs = []                                                         # where we have flown: the way home
        self.plan = None                                                         # the search under way: its steps and the next one, for "resume"
        self.mode, self.mission, self.gen, self.yaw, self.battery, self.flown = "on ground", "", None, None, 100.0, 0.0
        self.local = self.att = None; self.speed = 0.0; self.notes = deque(maxlen=5); self.truth = deque(maxlen=200); self.last_t = 0.0
        self.warned, self.dt = -99.0, 0.02; self.rate = deque(maxlen=50)

        rclpy.init(); n = self.node = rclpy.create_node("commander")
        n.create_subscription(PointCloud2, "/lidar/points", self.on_scan, 5)
        n.create_subscription(Odometry, "/drone/odom", lambda m: self.S.__setitem__("odom", m), 20)
        n.create_subscription(Int32, "/drone/floor", lambda m: self.S.__setitem__("floor", m.data), 5)
        n.create_subscription(Float32, "/drone/floor_height", lambda m: self.S.__setitem__("level", m.data), 5)
        n.create_subscription(String, "/drone/command", lambda m: self.cmds.append(m.data), 20)
        n.create_subscription(String, "/drone/teleop", self.on_teleop, 20)
        self.pub = {k: n.create_publisher(String, f"/drone/{k}", 20) for k in ("status", "event", "map_delta", "setpoint")}   # setpoint: for the demo recorder (Phase 4)
        self.spin = threading.Thread(target=self.ros_spin, daemon=True); self.spin.start()
        threading.Thread(target=self.listen, daemon=True).start()
        self.mav = mavutil.mavlink_connection("udpin:0.0.0.0:14540"); self.mav.wait_heartbeat(timeout=120)
        self.event("ready", f"Commander ready in {self.name}. Say 'help' for the commands.")

    def ros_spin(self):
        try: rclpy.spin(self.node)
        except Exception: pass                                                   # Ctrl+C: ROS shuts down first

    # ---------- inputs ----------
    def listen(self):                                                            # the simulator's clock (and true position, only to warn)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); s.bind(("127.0.0.1", 14600)); s.settimeout(1)
        while True:
            try: self.truth.append(json.loads(s.recv(400)))
            except socket.timeout: pass

    def on_teleop(self, m):
        k = json.loads(m.data); self.teleop = dict(**{a: float(np.clip(k.get(a, 0), -1, 1)) for a in TELEOP}, wall=time.time())

    @staticmethod
    def points(m):
        at = {f.name: f.offset for f in m.fields}; x = np.frombuffer(bytes(m.data), np.dtype(dict(names=["x", "y", "z"], formats=["<f4"] * 3, offsets=[at[c] for c in "xyz"], itemsize=m.point_step)))
        p = np.column_stack([x["x"], x["y"], x["z"]]).astype(float); r = np.linalg.norm(p, axis=1); return p[np.isfinite(r) & (r > 0.3) & (r < 30)]

    def on_scan(self, m):                                                        # every scan: keep it for the safety filter; two a second: into the map
        self.scans.append((time.time(), m)); o, S = self.S["odom"], self.S
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if o is None or S["floor"] is None or S["level"] is None or t - S["last_map"] < 0.5: return
        p, q = o.pose.pose.position, o.pose.pose.orientation; pos = np.array([p.x, p.y, p.z]) + self.off; level = S["level"] + self.off[2]
        if abs(pos[2] - level - BL.FLY) > 0.4: return                            # climbing, taking off or landing
        S["last_map"] = t; rot = Rotation.from_quat([q.x, q.y, q.z, q.w])
        with self.lock: self.map.add(rot.apply(self.points(m) + [0, 0, 0.13]) + pos, pos + rot.apply([0, 0, 0.13]), S["floor"], level); self.map.here(pos, S["floor"])
        self.version[S["floor"]] = self.version.get(S["floor"], 0) + 1

    # ---------- outputs ----------
    def event(self, kind, text):
        print(f"[{kind}] {text}", flush=True)
        self.pub["event"].publish(String(data=json.dumps(dict(t=round(self.now(), 1), kind=kind, text=text))))

    def now(self): return self.truth[-1][0] if self.truth else 0.0
    def floor(self): return self.S["floor"] or 0
    def level(self): return (self.S["level"] if self.S["level"] is not None else self.levels[0]) + self.off[2]
    def heading(self): return math.pi / 2 - self.att.yaw
    def armed(self): return bool(self.mav.motors_armed())

    def status(self):
        p = self.local if self.local is not None else self.home; lv = self.level()
        sim_speed = (self.rate[-1][0] - self.rate[0][0]) / max(self.rate[-1][1] - self.rate[0][1], 1e-6) if len(self.rate) > 1 else 0.0
        self.pub["status"].publish(String(data=json.dumps(dict(
            t=round(self.now(), 2), mode=self.mode, mission=self.mission, armed=self.armed(), x=round(float(p[0]), 3), y=round(float(p[1]), 3), z=round(float(p[2]), 3),
            yaw=round(self.heading(), 3) if self.att else 0.0, floor=self.floor(), level=round(lv, 3), alt=round(float(p[2] - lv), 2), speed=round(self.speed, 2),
            battery=round(self.battery, 1), sim_speed=round(sim_speed, 2), px4=list(self.notes), home=[round(float(v), 2) for v in self.home[:2]]))))

    def mapping(self):
        """Own thread: every 2 simulated seconds, the floors whose map changed (making the pictures takes up to 0.1 s a floor,
        too long for the flying loop, which must send PX4 a target every step)."""
        last = 0.0
        while True:
            time.sleep(0.1)
            if self.now() - last < 2.0: continue
            last = self.now(); new = [k for k, v in list(self.version.items()) if self.sent.get(k) != v]
            for k in new: self.sent[k] = self.version[k]
            try: self.publish_map(new)
            except Exception as e: print("map picture failed:", e, flush=True)

    def publish_map(self, floors):
        """Each floor's map as a small RGBA picture (clear = unknown, light = free, dark = wall), cut to the building plus 4 m."""
        X0, Y0, X1, Y1 = self.area
        for k in floors:
            with self.lock:
                if k not in self.map.floors: continue
                g = self.map.floors[k]; occ, free = g.occupied(), g.known_free(); fr = self.map.frontiers(k) if k == self.floor() else []
            (i0, j0), (i1, j1) = g.ij([X0 - 4, Y0 - 4]), g.ij([X1 + 4, Y1 + 4])
            o, f = occ[i0:i1, j0:j1].T[::-1], free[i0:i1, j0:j1].T[::-1]                   # rows = y, top row = north
            img = np.zeros((*o.shape, 4), np.uint8); img[f] = (225, 228, 232, 255); img[o] = (40, 44, 52, 255)
            ok, png = cv2.imencode(".png", img)
            self.pub["map_delta"].publish(String(data=json.dumps(dict(floor=k, x0=g.x0 + i0 * MP.RES, y0=g.y0 + j0 * MP.RES, res=MP.RES, w=o.shape[1], h=o.shape[0],
                png=base64.b64encode(png.tobytes()).decode(), frontiers=[[round(x, 2), round(y, 2)] for x, y, _ in fr], seen_m2=round(float(f.sum()) * MP.RES ** 2)))))

    # ---------- one target per simulated step ----------
    def pump(self):
        while (g := self.mav.recv_match(blocking=False)) is not None:
            k = g.get_type()
            if k == "LOCAL_POSITION_NED": self.local = np.array([g.y, g.x, -g.z]); self.speed = math.sqrt(g.vx ** 2 + g.vy ** 2 + g.vz ** 2)
            elif k == "ATTITUDE": self.att = g
            elif k == "STATUSTEXT": self.notes.append(g.text); self.event("px4", g.text)

    def tick(self):
        """Wait for the next simulated step and read everything new."""
        while not self.truth or self.truth[-1][0] == self.last_t: time.sleep(.001)
        t = self.truth[-1][0]; dt = t - self.last_t if self.last_t else 0.0; self.dt = min(dt, 0.1); self.last_t = t; self.pump(); self.rate.append((t, time.time()))
        if self.armed() and self.local is not None:                              # motors on: the battery drains (also on stairs and while taking off)
            self.flown += dt; self.battery = max(0.0, 100.0 * (1 - self.flown / ENDURANCE_S))
            if self.mode not in ("taking off", "landing") and (not self.crumbs or np.linalg.norm(self.local - self.crumbs[-1][:3]) > 0.3):
                self.crumbs.append((*self.local, self.floor()))                  # the way home, stairs included
        if self.local is not None and self.truth and t - self.warned > 10:           # referee: our position against the truth (simulation only)
            err = float(np.linalg.norm(self.local - self.truth[-1][1:4]))
            if err > 0.5 and self.armed(): self.warned = t; self.event("warning", f"own position is {err:.2f} m wrong (simulation check)")
        return dt

    def send(self, p, v=(0, 0, 0), yaw=None, acc=(0, 0, 0)):
        if yaw is not None: e = (yaw - self.yaw + math.pi) % (2 * math.pi) - math.pi; self.yaw += max(-.035, min(.035, e))
        self.mav.mav.set_position_target_local_ned_send(0, self.mav.target_system, self.mav.target_component, M.MAV_FRAME_LOCAL_NED, 0b100000000000,
            p[1], p[0], -p[2], v[1], v[0], -v[2], acc[1], acc[0], -acc[2], math.pi / 2 - self.yaw, 0)
        if self.local is not None and self.now() - getattr(self, "_sp_t", -1) >= 0.05:      # what we asked PX4 for, 20 times per simulated second (phase4/demo_recorder.py)
            self._sp_t = self.now(); self.pub["setpoint"].publish(String(data=json.dumps(dict(t=round(self.now(), 3), p=[round(float(x), 3) for x in p], v=[round(float(x), 3) for x in v],
                yaw=round(self.yaw, 4), pos=[round(float(x), 3) for x in self.local], heading=round(self.heading(), 4), floor=self.floor(), mode=self.mode, battery=round(self.battery, 1)))))

    def cmd(self, c, *p): self.mav.mav.command_long_send(self.mav.target_system, self.mav.target_component, c, 0, *(list(p) + [0] * (7 - len(p))))

    # ---------- what the drone does: generators that give one target per step ----------
    def hold(self, at=None):
        at = np.array(self.local if at is None else at, float); self.mode = "holding"
        while True: yield at, (0, 0, 0), None, (0, 0, 0)

    def takeoff(self):
        self.mode = "taking off"; start = self.local.copy(); t = time.time()
        if not self.armed():
            if np.linalg.norm(start[:2] - self.home[:2]) > 0.3: self.home = start.copy()        # took off somewhere else: that is home now
            self.yaw = self.heading(); self.flown = 0.0; self.battery = 100.0; self.crumbs = []
            while not self.armed():
                if time.time() - t > 60: raise RuntimeError("could not arm")
                for i in range(120):
                    if i == 60: self.cmd(M.MAV_CMD_DO_SET_MODE, 1, 6); self.cmd(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
                    yield start + [0, 0, .02], (0, 0, 0), None, (0, 0, 0)
        goal = np.array([*start[:2], self.level() + BL.FLY]); t0 = self.now()
        while abs(self.local[2] - goal[2]) > .1:
            if self.now() - t0 > 25: raise RuntimeError("did not reach flight height")
            yield goal, (0, 0, 0), None, (0, 0, 0)
        self.event("takeoff", f"Flying at {BL.FLY:.2f} m.")

    def line(self, p0, p1, vmax, exact=True, face=True):
        """The tour pilot's straight line (from fly_building.py): turn to face it (moves over FACE_MIN), speed up, cruise, slow down, then settle on the end point."""
        p0, p1 = np.array(p0), np.array(p1); D = np.linalg.norm(p1 - p0); u = (p1 - p0) / max(D, 1e-6); yaw = None
        if face and math.hypot(*(p1 - p0)[:2]) > FACE_MIN: yaw = math.atan2(*(p1 - p0)[1::-1]); yield from self.face(p0, yaw)
        v = min(vmax, math.sqrt(D * ACC)); ta = v / ACC; T = D / v + ta; t0 = self.now()
        while (t := self.now() - t0) < T:
            s, w = (.5 * ACC * t * t, ACC * t) if t < ta else (D - .5 * ACC * (T - t) ** 2, ACC * (T - t)) if t > T - ta else (v * (t - ta / 2), v)
            if np.linalg.norm(self.local - (p0 + u * s)) > 1.0: raise RuntimeError("more than 1 m off the planned line")
            yield p0 + u * s, u * w, yaw, u * (ACC if t < ta else -ACC if t > T - ta else 0)
        tol, vtol, limit = (.06, .12, 8) if exact else (.20, .40, 3); t0 = self.now(); good = 0
        while self.now() - t0 < limit and good < 5:
            yield p1, (0, 0, 0), yaw, (0, 0, 0)
            good = good + 1 if np.linalg.norm(self.local - p1) < tol and self.speed < vtol else 0

    def face(self, at, yaw):
        """Turn on the spot to heading `yaw` at TURN_W, holding `at`, until the real heading is within FACE_TOL (at most 10 s)."""
        at = np.array(at, float); y, t0 = self.yaw, self.now()
        while self.now() - t0 < 10:
            e = wrap(yaw - y)
            if abs(e) < 1e-3 and abs(wrap(yaw - self.heading())) < FACE_TOL: return
            y += max(-TURN_W * self.dt, min(TURN_W * self.dt, e)); yield at, (0, 0, 0), y, (0, 0, 0)

    def ahead(self, pts, d=1.0):
        """Heading towards the first of `pts` at least d m away (level distance), or None when all are closer: where to look while flying a path."""
        for p in pts:
            v = np.asarray(p[:2], float) - self.local[:2]
            if math.hypot(*v) >= d: return math.atan2(v[1], v[0])
        return None

    def look_around(self, at, s):
        t, y0, way = self.now(), self.yaw, 1                                     # one full turn, always left: a random side gave the VLA nothing to learn (issue 56)
        while self.now() - t < s: yield at, (0, 0, 0), y0 + way * 2 * math.pi * (self.now() - t) / s, (0, 0, 0)
        t = self.now()
        while self.now() - t < 2: yield at, (0, 0, 0), y0, (0, 0, 0)

    def turn(self, deg):
        """Operator's "turn left 90": turn on the spot by that much from the real heading, then hold. Checked against the real heading at the end."""
        at, y0, goal, t = np.array(self.local, float), self.heading(), math.radians(deg), self.now(); self.mode = "turning"; need = abs(goal) / TURN_W
        done, last = 0.0, y0
        while self.now() - t < need + 6 and not (self.now() - t > need and abs(done - goal) < 0.02):
            yield at, (0, 0, 0), y0 + goal * min((self.now() - t) / max(need, 1e-6), 1.0), (0, 0, 0)
            h = self.heading(); done += wrap(h - last); last = h
        self.event("done", f"Turned {'left' if done > 0 else 'right'} {abs(math.degrees(done)):.0f} degrees. Holding." + (" Say 'resume' to go on with the search." if self.plan else ""))
        yield from self.hold(at)

    def centre_door(self, at, door):
        """In front of a door: three fresh LiDAR scans, find the door's middle (door_finder.py), slide onto it."""
        t = time.time()
        while sum(w > t for w, _ in self.scans) < 3 and time.time() - t < 5: yield at, (0, 0, 0), None, (0, 0, 0)
        fresh = [m for w, m in self.scans if w > t][-3:]
        found, why = DF.find(np.vstack([DF.points(m) for m in fresh]), self.local, self.heading(), door, self.levels[door["floor"]]) if fresh else (None, "no scans")
        if not found: return np.zeros(3)
        dx = np.array([*found["shift"], 0.0]); yield from self.line(at, np.array(at) + dx, .3, face=False); return dx

    def in_background(self, job, what):
        """Run a slow job (seconds) in a thread while the drone keeps its place. The flying loop must never stop: PX4 leaves offboard
        when setpoints stop for 0.5 s, switches to Position mode, and without a hand controller it comes down (val_01: a 7.5 s plan, it fell over)."""
        out = {}
        def run():
            try: out["r"] = job()
            except Exception as e: out["e"] = e
        th = threading.Thread(target=run, daemon=True); th.start(); here = np.array(self.local, float); self.mission = what + " ..."
        while th.is_alive(): yield here, (0, 0, 0), None, (0, 0, 0)
        self.mission = ""
        if "e" in out: raise out["e"]
        return out["r"]

    def search(self, floors, resume=False):
        """The tour with a turn in every room (route.py), from the start mark. Uses the building plan: a stand-in until exploration takes stairs.
        resume: carry on with the last search (after a battery swap): the part already searched is flown again without the turns."""
        if resume: steps, info, what, done = self.plan["steps"], self.plan["info"], self.plan["what"], self.plan["next"]
        else:                                                                    # planning takes 5-8 s: first, and off the flying loop
            steps, info = yield from self.in_background(lambda: RT.Planner(self.d, search=True).tour(None if len(floors) == len(self.levels) else floors), "planning the search"); done = 1
            what = "the building" if len(floors) == len(self.levels) else "floor" + ("s " if len(floors) > 1 else " ") + " and ".join(map(str, floors))
        if not self.armed(): yield from self.takeoff()
        if np.linalg.norm(self.local[:2] - self.home[:2]) > 1.0 or self.floor() != 0:
            self.event("info", "Going to the start mark first."); yield from self.go_home(land=False)
        self.plan = dict(steps=steps, info=info, what=what, next=done)
        self.mode = "searching"; self.event("search", f"Searching {what}: {info['steps']} steps, {sum('look' in s for s in steps)} look spots, about {info['minutes']:.0f} simulated minutes plus the turns."
                                            + (f" Resuming at step {done}: flying the first {done - 1} without turning." if resume else ""))
        at = np.array(steps[0]["p"]); yield from self.line(self.local, at, .5); keep, landed_at = self.shortcut(steps, done)
        for i, s in enumerate(steps[1:], 1):
            again = i < done                                                     # searched before the battery swap: just fly through
            if again and i not in keep: continue                                 # ... and not into the rooms again
            self.mission = f"searching {what}: step {i}/{len(steps) - 1}" + (" (flying back to where it stopped)" if again else ""); goal = np.array(s["p"])
            if "door" in s and i not in landed_at:                               # (no door to centre on after a cut: the drone did not go through it)
                dx = yield from self.centre_door(at, next(q for q in self.d["doors"] if q["id"] == s["door"])); at = at + dx; goal = goal + dx
            tight = any("door" in q or "stairs" in q for q in steps[i:i + 2]); yield from self.line(at, goal, s["v"], tight); at = goal
            if "look" in s and not again: self.event("look", f"Looking around in room {s['look']}."); yield from self.look_around(at, LOOK_S)
            self.plan["next"] = max(self.plan["next"], i + 1)
        self.plan = None; self.mission = ""; self.event("done", f"Finished searching {what}. Back at the start mark, holding. Say 'land' or give a new command.")
        yield from self.hold(at)

    @staticmethod
    def shortcut(steps, done):
        """Steps to fly back to step `done` after a battery swap. A room visit goes in and out through the same door: a loop in the path.
        Loops are cut (jump to the latest step that comes back within 0.6 m at the same height), like go-home does.
        Returns (steps kept, steps reached by a cut)."""
        P = np.array([s["p"] for s in steps[:done + 1]], float); keep, cut, i = {0}, set(), 0
        while i < done:
            rest = P[i + 1:done + 1]; same = np.nonzero((np.hypot(*(rest[:, :2] - P[i, :2]).T) < 0.6) & (np.abs(rest[:, 2] - P[i, 2]) < 0.3))[0]
            j = i + 1 + int(same[-1]) if len(same) and same[-1] > 0 else i + 1
            if j > i + 1: cut.add(j)
            keep.add(j); i = j
        return keep, cut

    def filtered(self, goal_xy, z, v=V_SAFE, yaw=None):
        """One step towards goal_xy through the safety filter; returns the target. The filter sees the newest LiDAR scan."""
        pos = self.local[:2]; dv = goal_xy - pos; want = dv / max(np.linalg.norm(dv), 1e-6) * min(v, 2 * np.linalg.norm(dv))
        return self.safe_step(want, z, yaw)

    def safe_step(self, want, z, yaw=None):
        h = self.heading(); m = self.scans[-1][1] if self.scans else None; obs = np.zeros((0, 2))
        if m is not None: obs = SF.body_points(self.points(m)) @ np.array([[math.cos(h), math.sin(h)], [-math.sin(h), math.cos(h)]])
        safe, _ = SF.safe_velocity(np.asarray(want, float), obs); pos = self.local[:2]
        return np.array([*(pos + safe * 0.4), z]), (*safe, 0.0), yaw, (0, 0, 0)

    def explore(self):
        """Frontier exploration of this floor (explore.py) inside the building's outline, through the safety filter."""
        if not self.armed(): yield from self.takeoff()
        k = self.floor(); z = self.level() + BL.FLY; self.mode = "exploring"; self.event("explore", f"Exploring floor {k}.")
        while k not in self.map.floors: yield self.local.copy(), (0, 0, 0), None, (0, 0, 0)
        ex = EX.Explorer(self.map, k, self.area); path = goal = None; tp = -9.0; best = (9.0, self.now())
        while True:
            pos = self.local[:2].copy()
            if path is None or self.now() - tp > 3.0 or not path:
                with self.lock: path = ex.plan(np.array([*pos, z]))
                tp = self.now()
                if path is None: break
                path = [np.array(p) for p in path[1:]] or [pos]
                if goal is None or np.linalg.norm(path[-1] - goal) > .3: goal = path[-1]; best = (np.linalg.norm(goal - pos), self.now())
            while path and np.linalg.norm(path[0] - pos) < .15: path.pop(0)
            if not path: path = None; yield np.array([*pos, z]), (0, 0, 0), None, (0, 0, 0); continue
            with self.lock: seen = float(self.map.floors[k].known_free(EX.PLAN_LOW).sum() * MP.RES ** 2)
            self.mission = f"exploring floor {k}: {seen:.0f} m2 seen, {len(ex.done)} goals given up"
            yaw = self.ahead(path)
            if yaw is not None and abs(wrap(yaw - self.yaw)) > 0.8: yield from self.face(np.array([*pos, z]), yaw); best = (best[0], self.now()); continue
            yield self.filtered(path[0], z, yaw=yaw)
            g = np.linalg.norm(path[-1] - pos)
            if g < best[0] - .1: best = (g, self.now())
            elif self.now() - best[1] > 8: ex.done.append(tuple(goal)); path = goal = None
        self.mission = ""; self.event("done", f"Floor {k} explored: nothing new to see. Holding."); yield from self.hold()

    def home_route(self):
        """The way back to the start mark along our own path, cutting out loops. Returns (points, length in m)."""
        c = np.array([p[:3] for p in self.crumbs] + [self.home + [0, 0, 0]], float); c[-1, 2] = self.levels[0] + self.off[2] + BL.FLY
        route, i = [self.local.copy()], len(c) - 1                                # walk back from now, jumping to the oldest crumb that is close by
        while True:
            r = route[-1]; near = np.nonzero((np.hypot(*(c[:i, :2] - r[:2]).T) < 0.6) & (np.abs(c[:i, 2] - r[2]) < 0.3))[0]
            i = near[0] if len(near) else i - 1
            if i < 0: break
            route.append(c[i])
        route.append(c[-1]); return route, float(sum(np.linalg.norm(a - b) for a, b in zip(route, route[1:])))

    def battery_for_home(self):
        """% of battery the way home needs now, with the spare for landing. Worked out every 10 simulated seconds (it walks the whole path)."""
        if self.now() - getattr(self, "_need_t", -1e9) > 10: self._need_t, self._need = self.now(), 100 * self.home_route()[1] / HOME_SPEED / ENDURANCE_S + HOME_SPARE
        return self._need

    def go_home(self, land=True):
        """Back to the start mark along our own path (no floor plan needed), cutting out loops; the safety filter on level parts."""
        if not self.armed(): self.event("info", "Already on the ground."); return
        self.mode = "going home"; route, length = self.home_route(); self.event("home", f"Going home along my own path: {length:.0f} m.")
        for n, p in enumerate(route[1:]):
            self.mission = f"going home: {n}/{len(route) - 1}"
            yaw = self.ahead(route[n + 1:])                                      # look along the way back; a big turn is made on the spot first
            if yaw is not None and abs(wrap(yaw - self.yaw)) > 0.8: yield from self.face(self.local.copy(), yaw)
            t1 = self.now()
            while np.linalg.norm(self.local - p) > (.15 if n == len(route) - 2 else .3):
                if self.now() - t1 > 20: raise RuntimeError("stuck on the way home")
                yaw = self.ahead(route[n + 1:])
                if abs(p[2] - self.local[2]) > 0.15:                             # stairs: follow the path we flew, slowly, no filter (it was safe)
                    dv = p - self.local; yield self.local + dv / max(np.linalg.norm(dv), 1e-6) * min(.3, np.linalg.norm(dv)), (0, 0, 0), yaw, (0, 0, 0)
                else: yield self.filtered(p[:2], p[2], yaw=yaw)
        self.mission = ""
        if land: yield from self.land()

    def land(self):
        self.mode = "landing"; self.cmd(M.MAV_CMD_NAV_LAND); t = time.time()
        while self.armed() and time.time() - t < 90: yield None
        self.mode = "on ground"; self.event("landed", f"Landed. Battery {self.battery:.0f}%." + (f" The search stopped at step {self.plan['next']}: swap the battery and say 'resume'." if self.plan else ""))
        while True: yield None

    def teleop_mode(self):
        """The operator's keys: speeds in the drone's own frame, turned into the building frame, through the safety filter."""
        if not self.armed(): yield from self.takeoff()
        self.mode = "teleop"; self.mission = "keys: W/S forward, A/D sideways, Q/E turn, R/F up and down"; z = self.local[2]; self.yaw = self.heading(); stop = None
        while True:
            k = self.teleop if time.time() - self.teleop["wall"] < 0.6 else dict(vx=0, vy=0, vz=0, wz=0)   # keys let go, or the link dropped them: stop
            if not any(k[a] for a in TELEOP):                                    # no key: stay where the keys were let go (not where it coasts to)
                if stop is None: stop = np.array([*self.local[:2], z])
                yield stop, (0, 0, 0), None, (0, 0, 0); continue
            stop = None
            h = self.heading(); fwd = np.array([k["vx"] * TELEOP["vx"], k["vy"] * TELEOP["vy"]]); want = np.array([[math.cos(h), -math.sin(h)], [math.sin(h), math.cos(h)]]) @ fwd
            lv = self.level(); z = float(np.clip(z + k["vz"] * TELEOP["vz"] * self.dt, lv + 0.5, lv + 2.0))
            target = self.safe_step(want, z, self.yaw + k["wz"] * TELEOP["wz"] * self.dt)
            yield target

    # ---------- the main loop ----------
    def start(self, action, arg):
        flying = self.armed()
        if action in ("search", "explore", "home", "land", "teleop") and self.local is None: return self.event("reply", "No position yet: is the stack running?")
        if action == "status":
            p = self.local; return self.event("reply", f"{self.mode}; floor {self.floor()}, x {p[0]:.1f} y {p[1]:.1f}, {p[2] - self.level():.1f} m up; battery {self.battery:.0f}%; {len(self.crumbs)} path points.")
        if action == "land" and not flying: return self.event("reply", "I am on the ground.")
        if action == "hold" and not flying: return self.event("reply", "I am on the ground.")
        if action == "turn" and not flying: return self.event("reply", "I am on the ground. Say 'take off' first.")
        if action == "takeoff" and flying: return self.event("reply", "I am already flying.")
        if action == "resume" and not self.plan: return self.event("reply", "There is no unfinished search to resume.")
        if self.gen: self.gen.close()
        self.mission = ""
        self.gen = dict(takeoff=lambda: self._then_hold(self.takeoff()), hold=lambda: self.hold(), land=lambda: self.land(), home=lambda: self.go_home(),
                        teleop=lambda: self.teleop_mode(), explore=lambda: self.explore(), search=lambda: self.search(arg), resume=lambda: self.search(None, resume=True), turn=lambda: self.turn(arg))[action]()
        floors, deg = (arg or [], 0) if action == "search" else ([], arg if action == "turn" else 0)      # arg is a list of floors for a search, a number for a turn
        self.event("reply", {"takeoff": "Taking off.", "hold": "Holding here.", "land": "Landing here.", "home": "Going home.", "teleop": "Teleop: you have control (W A S D, Q E, R F).",
                             "explore": "Exploring this floor.", "turn": f"Turning {'right' if deg < 0 else 'left'} {abs(deg)} degrees.", "resume": f"Resuming the search at step {self.plan['next'] if self.plan else 0}.", "search": "Searching " + ("the building." if len(floors) == len(self.levels) else f"floor(s) {floors}.")}[action])

    def _then_hold(self, g): yield from g; yield from self.hold()

    def run(self):
        t = time.time()
        while self.local is None or self.att is None:
            self.pump(); time.sleep(.05)
            if time.time() - t > 120: raise SystemExit("no position from PX4")
        self.yaw = self.heading(); shown = 0.0; threading.Thread(target=self.mapping, daemon=True).start()
        while True:
            self.tick()
            while self.cmds:
                try: text = json.loads(self.cmds.popleft()).get("text", "")
                except ValueError: continue
                self.event("command", f"> {text}"); action, arg = understand(text, len(self.levels))
                if action is None: self.event("reply", arg)
                else:
                    try: self.start(action, arg)
                    except Exception as e: self.event("error", f"{action} failed: {e}")
            if self.armed() and self.local is not None and self.mode not in ("going home", "landing", "taking off") and self.battery < max(GO_HOME_AT, self.battery_for_home()):
                self.event("warning", f"Battery {self.battery:.0f}%: just enough to fly home ({self.battery_for_home():.0f}% needed with the spare): going home."); self.start("home", None)
            sp = None
            if self.gen:
                try: sp = next(self.gen)
                except StopIteration: self.gen = self.hold() if self.armed() else None; sp = next(self.gen) if self.gen else None
                except Exception as e:
                    self.event("error", f"{self.mode} stopped: {e}. Holding."); self.mission = ""; self.gen = self.hold() if self.armed() else None; sp = next(self.gen) if self.gen else None
            if sp is not None: self.send(*sp)
            if self.now() - shown >= 0.2: shown = self.now(); self.status()


if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("building"); a = ap.parse_args()
    c = Commander(a.building)
    try: c.run()
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): rclpy.shutdown()
        c.spin.join(3)
