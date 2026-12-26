"""Ground control station (GCS v1): a web page on http://localhost:8080 for the operator.
   cd ~/indoor_drone/phase3 && source /opt/ros/humble/setup.bash && source ../ws/install/setup.bash && python3 gcs/server.py

The page shows the live camera with YOLO's boxes, the live map of every floor, where the drone is, the people found (with their
pictures), the radio link, and a mission log; it takes buttons, text commands and teleop keys.
This server is the ground side of the radio: everything from the drone comes in on /gcs/... after the radio model
(building/link_model.py), and the operator's commands go out on /gcs/command and /gcs/teleop, through the same radio to the drone.
Two things do not go through the radio, because they are not the drone's: the link quality (the ground station measures it)
and, if the page asks for it, the simulator's true position and the real people (debug overlay, simulation only).

The Start button launches the whole stack for a building, each program with its own log in gcs/logs/BUILDING_DATE_TIME/:
   simulator (visible window, own position) -> FAST-LIO2, floor manager, to_px4, person tracker, radio, commander."""
import asyncio, glob, json, math, os, signal, subprocess, threading, time
from collections import deque
import rclpy
from aiohttp import WSMsgType, web
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
HERE = os.path.dirname(os.path.abspath(__file__)); P3 = os.path.dirname(HERE); ROOT = os.path.dirname(P3); WORLDS = f"{ROOT}/building/worlds"
LOGS = f"{HERE}/logs"; os.makedirs(LOGS, exist_ok=True)


class Stack:
    """Starts and stops the simulator and the onboard programs, like the terminals of a normal own-position flight."""
    ORDER = ["sim", "lio", "fm", "px4", "people", "radio", "commander"]

    def __init__(self, say):
        self.say, self.p, self.building, self.state = say, {}, None, "stopped"

    def programs(self, b):
        w = f"../building/worlds/{b}.json"
        return dict(lio=["../ws/install/fast_lio/lib/fast_lio/fastlio_mapping", "--ros-args", "--params-file", "fastlio_x500.yaml"],
                    fm=["python3", "-W", "ignore", "-u", "floor_manager_node.py"], px4=["python3", "-W", "ignore", "-u", "to_px4.py", w],
                    people=["python3", "-W", "ignore", "-u", "person_node.py", w, "--out", f"runs/person/{b}_gcs_{time.strftime('%m%d_%H%M')}.json"],
                    radio=["python3", "-W", "ignore", "-u", "../building/link_model.py", w],
                    commander=["python3", "-W", "ignore", "-u", os.environ.get("COMMANDER", "commander.py"), w])       # COMMANDER=../phase4/vla_commander.py: the VLA flies the searches

    def run(self, name, argv, cwd=P3):
        self.p[name] = subprocess.Popen(argv, cwd=cwd, stdout=open(f"{self.logs}/{name}.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)

    def start(self, b):
        if self.state != "stopped": return self.say("stack", f"The stack is {self.state}.")
        self.building, self.state = b, "starting"; self.logs = f"{LOGS}/{b}_{time.strftime('%m%d_%H%M')}"; os.makedirs(self.logs, exist_ok=True)   # one folder per run
        threading.Thread(target=self._start, args=(b,), daemon=True).start()

    def _start(self, b):
        try:
            sim_log = f"{ROOT}/phase1/logs/sim.log"; open(sim_log, "w").close()
            self.say("stack", f"Starting the simulator with {b} (the Isaac window opens; about a minute)...")
            self.run("sim", ["./start.sh", "x500", "--sensors", "--own-position", "--building", f"../building/worlds/{b}.json"], cwd=f"{ROOT}/phase1")
            t = time.time()
            while "DRONE_READY" not in open(sim_log).read():
                if time.time() - t > 240 or self.state != "starting": raise RuntimeError(f"the simulator did not get ready (see {self.logs}/sim.log)")
                time.sleep(1)
            time.sleep(6)
            for name, argv in self.programs(b).items(): self.run(name, argv); time.sleep(1)
            self.state = "running"; self.say("stack", f"Stack running for {b}. Wait for 'Commander ready', then say 'take off' or pick a mode.")
        except Exception as e:
            self.say("error", f"Start failed: {e}"); self.stop()

    def stop(self):
        if self.state == "stopped": return
        self.state = "stopping"; self.say("stack", "Stopping the stack...")
        threading.Thread(target=self._stop, daemon=True).start()

    def _stop(self):
        for name in reversed(self.ORDER[1:]):                       # Ctrl+C first: the person tracker saves its results
            if name in self.p and self.p[name].poll() is None: os.killpg(self.p[name].pid, signal.SIGKILL if name == "lio" else signal.SIGINT)
        time.sleep(4)
        for name, pr in self.p.items():
            if name != "sim" and pr.poll() is None: os.killpg(pr.pid, signal.SIGKILL)
        subprocess.run([f"{ROOT}/phase1/stop.sh"], cwd=f"{ROOT}/phase1", stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if "sim" in self.p and self.p["sim"].poll() is None:
            os.killpg(self.p["sim"].pid, signal.SIGTERM)
            try: self.p["sim"].wait(15)
            except subprocess.TimeoutExpired: os.killpg(self.p["sim"].pid, signal.SIGKILL)
        self.p = {}; self.state = "stopped"; self.say("stack", "Stack stopped.")

    def alive(self): return {n: (n in self.p and self.p[n].poll() is None) for n in self.ORDER}


class Ground:
    """The ROS side: what arrives from the drone, kept for new browser tabs and passed on to every open tab."""
    def __init__(self, loop):
        self.loop, self.clients = loop, set()
        self.last = dict(status=None, link=None); self.maps, self.people, self.events = {}, {}, deque(maxlen=300); self.truth = None; self.truth_t = 0.0
        self.building = None; self.stack = Stack(self.say)
        rclpy.init(); n = self.node = rclpy.create_node("gcs")
        n.create_subscription(String, "/gcs/status", lambda m: self.got("status", m.data), 20)
        n.create_subscription(String, "/gcs/event", lambda m: self.got("event", m.data), 50)
        n.create_subscription(String, "/gcs/map_delta", lambda m: self.got("map", m.data), 20)
        n.create_subscription(String, "/gcs/person_report", lambda m: self.got("person", m.data), 50)
        n.create_subscription(String, "/link/state", lambda m: self.got("link", m.data), 10)
        n.create_subscription(CompressedImage, "/gcs/video", self.on_video, 2)
        n.create_subscription(Odometry, "/ground_truth/odom", self.on_truth, 10)
        self.cmd_pub, self.key_pub = n.create_publisher(String, "/gcs/command", 10), n.create_publisher(String, "/gcs/teleop", 10)
        threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()

    def push(self, msg):                                            # from any thread: to every open page
        self.loop.call_soon_threadsafe(lambda: [asyncio.ensure_future(self._send(c, msg)) for c in list(self.clients)])

    async def _send(self, ws, msg):
        try: await (ws.send_bytes(msg) if isinstance(msg, bytes) else ws.send_str(msg))
        except Exception: self.clients.discard(ws)

    def say(self, kind, text):
        self.got("event", json.dumps(dict(t=None, kind=kind, text=text, ground=True)))

    def got(self, kind, data):
        d = json.loads(data)
        if kind == "map": self.maps[d["floor"]] = d
        elif kind == "person" and d.get("gone"): self.people.pop(d["id"], None)            # the same person as an earlier number
        elif kind == "person": self.people[d["id"]] = {**self.people.get(d["id"], {}), **d}; d = self.people[d["id"]]
        elif kind == "event": self.events.append(d)
        else: self.last[kind] = d
        self.push(json.dumps(dict(type=kind, data=d)))

    def on_video(self, m): self.push(bytes(m.data))

    def on_truth(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation; t = time.time()
        if t - self.truth_t < 0.2: return
        self.truth_t = t; self.truth = dict(x=p.x, y=p.y, z=p.z, yaw=math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        self.push(json.dumps(dict(type="truth", data=self.truth)))

    def building_info(self, b):
        """The building's outline and start mark (the operator knows these), plus the real people for the debug overlay."""
        d = json.load(open(f"{WORLDS}/{b}.json"))
        return dict(name=b, footprint=d["footprint"], start=d["entry"]["start"][:2], levels=d["levels"],
                    real_people=[dict(id=p["id"], floor=p["floor"], x=p["x"], y=p["y"], pose=p["pose"]) for p in d["people"]])

    def hello(self):
        out = [dict(type="buildings", data=sorted(os.path.basename(f)[:-5] for f in glob.glob(f"{WORLDS}/*.json") if os.path.basename(f)[:4] in ("val_", "test", "phas")))]
        if self.building: out.append(dict(type="building", data=self.building_info(self.building)))
        out += [dict(type="map", data=m) for m in self.maps.values()] + [dict(type="person", data=p) for p in self.people.values()]
        out += [dict(type="event", data=e) for e in self.events] + [dict(type=k, data=v) for k, v in self.last.items() if v]
        return [json.dumps(o) for o in out]

    def handle(self, d):
        k = d.get("type")
        if k == "command": self.cmd_pub.publish(String(data=json.dumps(dict(text=d["text"])))); self.say("operator", f"> {d['text']}")
        elif k == "teleop": self.key_pub.publish(String(data=json.dumps({a: d.get(a, 0) for a in ("vx", "vy", "vz", "wz")})))
        elif k == "start":
            if self.stack.state == "stopped":
                self.building = d["building"]; self.maps, self.people, self.events = {}, {}, deque(maxlen=300); self.push(json.dumps(dict(type="reset", data=None)))
                self.push(json.dumps(dict(type="building", data=self.building_info(self.building)))); self.stack.start(self.building)
            else: self.say("stack", f"The stack is {self.stack.state}.")
        elif k == "stop": self.stack.stop()
        elif k == "building" and self.stack.state == "stopped":         # look at a building before starting
            self.building = d["building"]; self.push(json.dumps(dict(type="building", data=self.building_info(self.building))))


async def main():
    g = Ground(asyncio.get_running_loop())

    async def ws_handler(req):
        ws = web.WebSocketResponse(max_msg_size=0); await ws.prepare(req); g.clients.add(ws)
        for m in g.hello(): await ws.send_str(m)
        async for msg in ws:
            if msg.type == WSMsgType.TEXT:
                try: g.handle(json.loads(msg.data))
                except Exception as e: g.say("error", f"bad message from the page: {e}")
        g.clients.discard(ws); return ws

    async def stack_state():
        while True:
            await asyncio.sleep(1); g.push(json.dumps(dict(type="stack", data=dict(state=g.stack.state, building=g.stack.building, alive=g.stack.alive()))))

    app = web.Application(); app.router.add_get("/ws", ws_handler)
    app.router.add_get("/", lambda r: web.FileResponse(f"{HERE}/static/index.html")); app.router.add_static("/static", f"{HERE}/static")
    runner = web.AppRunner(app); await runner.setup(); await web.TCPSite(runner, "127.0.0.1", 8080, reuse_address=True).start()
    print("Command center: open http://localhost:8080", flush=True); asyncio.ensure_future(stack_state())
    try: await asyncio.Event().wait()
    finally:
        if g.stack.state != "stopped": g.stack._stop()


if __name__ == "__main__":
    try: asyncio.run(main())
    except KeyboardInterrupt: pass
